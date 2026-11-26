/*
 * physics_thread.c - Physics bound to real time: one mj_step() of 1 ms
 * every 1 ms period, whatever the other threads do.
 *
 * Phase 4a: the locomotion control still runs here, every
 * CONTROL_DECIMATION steps, as in phase 3. In phase 4b it moves to the
 * coordinator and leg threads, and this thread only copies the desired
 * angles into ctrl[].
 */
#include "physics_thread.h"

#include "common.h"
#include "gait.h"
#include "rt_utils.h"
#include "shared_state.h"

#define CONTROL_DECIMATION (PHYSICS_HZ / CONTROL_HZ)   /* 10 physics steps */

/* Control state: private to this thread (phase 4a only). */
static gait_state_t gait;
static double       leg_q[NUM_LEGS][JOINTS_PER_LEG];   /* desired angles */

/* Back to the "stand" keyframe; gait standing still. Caller holds sim lock. */
static void reset_robot(const physics_args_t *a)
{
    mj_resetDataKeyframe(a->m, a->d, 0);
    mj_forward(a->m, a->d);
    gait_init(&gait);
    for (int leg = 0; leg < NUM_LEGS; leg++)
        for (int j = 0; j < JOINTS_PER_LEG; j++)
            leg_q[leg][j] = a->d->ctrl[JOINTS_PER_LEG * leg + j];
}

/* Coordinator + 6 legs, sequentially (phase 4a). Caller holds sim lock. */
static void control_tick(mjData *d, body_cmd_t target)
{
    gait_step(&gait, target, 1.0 / CONTROL_HZ);
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        leg_update(leg, &gait, leg_q[leg]);   /* on error: last angles */
        for (int j = 0; j < JOINTS_PER_LEG; j++)
            d->ctrl[JOINTS_PER_LEG * leg + j] = leg_q[leg][j];
    }
}

void *physics_thread(void *arg)
{
    const physics_args_t *a = arg;
    rt_period_t period;
    long step = 0;

    rt_period_start(&period, NSEC_PER_SEC / PHYSICS_HZ, TASK_PHYSICS);

    while (shared_running()) {
        /* 1. Read the other shared resources BEFORE taking sim_mutex:
         *    never two locks held together. */
        body_cmd_t target = cmd_get();
        int do_reset = reset_take();

        /* 2. Critical section on mjData: as short as possible. */
        sim_lock();
        if (do_reset && a->m->nkey > 0) {
            reset_robot(a);
            step = 0;
        }
        if (a->is_hexapod && step % CONTROL_DECIMATION == 0)
            control_tick(a->d, target);
        mj_step(a->m, a->d);
        sim_unlock();
        step++;

        /* 3. Deadline bookkeeping, then sleep until the next 1 ms tick. */
        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
