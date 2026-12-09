/* gait_controller.c - Gait + IK of the 6 legs, 100 Hz, priority 75. */
#include "gait_controller.h"

#include "common.h"
#include "gait.h"
#include "rt_utils.h"
#include "shared_state.h"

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
    double q[NUM_JOINTS];           /* last valid targets */
    rt_period_t period;

    gait_init(&gait);
    joint_targets_get(q);           /* "stand", set by main */
    rt_period_start(&period, NSEC_PER_SEC / CONTROL_HZ, TASK_GAIT);

    while (shared_running()) {
        if (reset_take(RESET_GAIT))
            gait_init(&gait);

        system_state_t sys;
        system_state_read(&sys);
        gait_step(&gait, limit_cmd(cmd_get(), sys.speed_scale), dt);
        gait_set_height(&gait, sys.sit ? SIT_HEIGHT : STAND_HEIGHT, dt);

        /* A broken leg keeps its last targets. */
        for (int leg = 0; leg < NUM_LEGS; leg++)
            if (!(sys.broken_legs & (1u << leg)))
                leg_update(leg, &gait, q + JOINTS_PER_LEG * leg);
        joint_targets_set(q);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
