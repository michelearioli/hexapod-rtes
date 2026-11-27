/*
 * gait_thread.c - Gait coordinator (1 thread) and legs (6 threads).
 *
 * One control cycle, every 10 ms:
 *
 *   coordinator                         leg i (x6)
 *   -----------                         ----------
 *   ramp command, advance phase
 *   cycle_publish(gait, stop)
 *   barrier A  ----------------------->  barrier A   (released together)
 *   barrier B  (waits for the slowest)   cycle_read, trajectory + IK,
 *                                         leg_angles_set(i, q)
 *              <-----------------------  barrier B
 *   sleep until next period              back to barrier A
 *
 * All 7 threads are on core 0 with SCHED_FIFO: the coordinator (75) runs
 * first, then blocks on B and the legs (70) run one after the other.
 */
#include "gait_thread.h"

#include <time.h>

#include "common.h"
#include "gait.h"
#include "rt_utils.h"
#include "shared_state.h"

#define CONTROL_PERIOD_NS (NSEC_PER_SEC / CONTROL_HZ)   /* 10 ms */

/* Reduced performance decided by the supervisor: the limits shrink, the
 * command is clamped to them. The ramp in gait_step() then slows the
 * robot down smoothly instead of with a jump. */
static double clampd(double v, double lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

static body_cmd_t limit_cmd(body_cmd_t c, double scale)
{
    c.vx = clampd(c.vx, scale * VX_MAX);
    c.vy = clampd(c.vy, scale * VY_MAX);
    c.wz = clampd(c.wz, scale * WZ_MAX);
    return c;
}

void *coordinator_thread(void *arg)
{
    (void)arg;
    gait_state_t gait;
    rt_period_t  period;

    gait_init(&gait);
    start_barrier_wait();               /* every thread exists */
    rt_period_start(&period, CONTROL_PERIOD_NS, TASK_COORD);

    for (;;) {
        /* 1. Decide and publish. Only the coordinator reads `running`:
         *    the decision to stop reaches every leg through the same
         *    published data, so all 7 threads exit at the same point. */
        int stop = !shared_running();
        if (reset_take(RESET_GAIT))
            gait_init(&gait);
        if (!stop) {
            system_state_t sys;
            system_state_read(&sys);            /* then cmd: one lock at a time */
            gait_step(&gait, limit_cmd(cmd_get(), sys.speed_scale),
                      1.0 / CONTROL_HZ);
            /* Sit: speed_scale is 0, so the gait first stops with all
             * feet down; only then gait_set_height() lowers the body. */
            gait_set_height(&gait, sys.sit ? SIT_HEIGHT : STAND_HEIGHT,
                            1.0 / CONTROL_HZ);
        }

        /* The cycle release is the coordinator's own release: every leg
         * must finish within the same 10 ms period. */
        gait_cycle_t cycle = { gait, period.release, stop };
        cycle_publish(&cycle);

        /* 2. Release the legs. */
        cycle_barrier_a();
        if (stop)
            break;

        /* 3. Wait until every leg has written its angles: only then may
         *    the next cycle overwrite the published data. */
        struct timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        cycle_barrier_b();
        clock_gettime(CLOCK_MONOTONIC, &t1);
        health_report_wait(TASK_COORD, timespec_diff_ns(&t1, &t0));

        /* 4. The response time includes the wait at B: a late leg makes
         *    the coordinator late too. */
        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}

void *leg_thread(void *arg)
{
    const int leg  = *(const int *)arg;
    const int task = TASK_LEG0 + leg;

    /* Last valid angles: kept when the IK rejects a target. */
    double q[JOINTS_PER_LEG];
    leg_angles_get(leg, q);
    start_barrier_wait();               /* every thread exists */

    for (;;) {
        /* No timer of its own: the leg is released by barrier A. Its
         * response time is measured from the cycle release published by
         * the coordinator, not from when this thread got the CPU: the 6
         * legs share core 0 and run one after the other, so the last one
         * also counts the time spent waiting for the others. */
        cycle_barrier_a();

        gait_cycle_t cycle;
        cycle_read(&cycle);
        if (cycle.stop)
            break;                      /* everyone leaves after A */

        /* A broken leg (detected by the supervisor) stops commanding its
         * servos: it keeps the last angles. The thread still goes through
         * both barriers every cycle, or the other 6 threads would wait for
         * it forever: the fault stays inside this leg. */
        system_state_t sys;
        system_state_read(&sys);            /* many readers: rwlock */
        if (!(sys.broken_legs & (1u << leg))) {
            leg_update(leg, &cycle.gait, q);   /* trajectory + IK */
            leg_angles_set(leg, q);
        }
        rt_report_job(task, &cycle.release, CONTROL_PERIOD_NS);

        cycle_barrier_b();
    }
    return NULL;
}
