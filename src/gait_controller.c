/*
 * gait_controller.c - The walking controller: one periodic thread, 100 Hz.
 *
 * Each cycle: ramp the keyboard command, advance the gait phase, then
 * compute the foot trajectory + IK of the 6 legs one after the other and
 * publish the 18 joint targets for the physics thread.
 */
#include "gait_controller.h"

#include "common.h"
#include "gait.h"
#include "rt_utils.h"
#include "shared_state.h"

/* Reduced performance decided by the supervisor: the command is clamped
 * to smaller limits, and the ramp in gait_step() slows the robot down
 * smoothly instead of with a jump. */
static double clampd(double v, double lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

static body_cmd_t limit_cmd(body_cmd_t c, double scale)
{
    c.vx = clampd(c.vx, scale * VX_MAX);
    c.vy = clampd(c.vy, scale * VY_MAX);
    c.wz = clampd(c.wz, scale * WZ_MAX);
    return c;
}

void *gait_controller_thread(void *arg)
{
    (void)arg;
    const double dt = 1.0 / CONTROL_HZ;
    gait_state_t gait;
    double q[NUM_JOINTS];           /* last valid targets, kept on IK errors */
    rt_period_t period;

    gait_init(&gait);
    joint_targets_get(q);           /* "stand", set by main */
    rt_period_start(&period, NSEC_PER_SEC / CONTROL_HZ, TASK_GAIT);

    while (shared_running()) {
        if (reset_take(RESET_GAIT))
            gait_init(&gait);

        system_state_t sys;
        system_state_read(&sys);            /* then cmd: one lock at a time */
        gait_step(&gait, limit_cmd(cmd_get(), sys.speed_scale), dt);
        /* Sit: speed_scale is 0, so the gait first stops with all feet
         * down; only then gait_set_height() lowers the body. */
        gait_set_height(&gait, sys.sit ? SIT_HEIGHT : STAND_HEIGHT, dt);

        /* A broken leg (detected by the supervisor) is no longer
         * commanded: it keeps its last targets. */
        for (int leg = 0; leg < NUM_LEGS; leg++)
            if (!(sys.broken_legs & (1u << leg)))
                leg_update(leg, &gait, q + JOINTS_PER_LEG * leg);
        joint_targets_set(q);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
