/*
 * physics_thread.c - Physics bound to real time: one mj_step() of 1 ms
 * every 1 ms period, whatever the other threads do. If a leg is late,
 * the physics keeps going with the last angles it received.
 *
 * Only this thread writes mjData. Desired angles arrive through the
 * shared buffer (one mutex per leg) and are copied into ctrl[] here.
 *
 * Servos off: a MuJoCo position servo produces
 *     force = kp * ctrl - kp * qpos      (gainprm[0] = kp, biasprm[1] = -kp)
 * Setting both to 0 gives zero torque: the joint is free, only its
 * damping is left. Restoring kp turns the servo back on.
 */
#include "physics_thread.h"

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

static double servo_kp[NUM_JOINTS];     /* gains from the model */

/* Called under sim_mutex: it changes mjModel, which main reads to draw. */
static void set_servos(mjModel *m, int on)
{
    for (int i = 0; i < NUM_JOINTS; i++) {
        m->actuator_gainprm[mjNGAIN * i + 0] = on ? servo_kp[i] : 0.0;
        m->actuator_biasprm[mjNBIAS * i + 1] = on ? -servo_kp[i] : 0.0;
    }
}

void *physics_thread(void *arg)
{
    const physics_args_t *a = arg;
    rt_period_t period;
    double q[NUM_LEGS][JOINTS_PER_LEG];
    int servos_on = 1;                  /* as in the model */

    if (a->is_hexapod)
        for (int i = 0; i < NUM_JOINTS; i++)
            servo_kp[i] = a->m->actuator_gainprm[mjNGAIN * i + 0];

    start_barrier_wait();               /* every thread exists */
    rt_period_start(&period, NSEC_PER_SEC / PHYSICS_HZ, TASK_PHYSICS);

    while (shared_running()) {
        /* 1. Read the other shared resources BEFORE taking sim_mutex:
         *    never two locks held together. One leg lock at a time. */
        int do_reset = reset_take(RESET_PHYSICS);
        system_state_t sys;
        system_state_read(&sys);
        int want_on = !sys.servos_off;
        if (a->is_hexapod)
            for (int leg = 0; leg < NUM_LEGS; leg++)
                leg_angles_get(leg, q[leg]);

        /* 2. Critical section on mjData: as short as possible. */
        sim_lock();
        if (do_reset && a->m->nkey > 0) {
            mj_resetDataKeyframe(a->m, a->d, 0);
            mj_forward(a->m, a->d);
        }
        if (a->is_hexapod && want_on != servos_on) {
            set_servos(a->m, want_on);  /* only on a change */
            servos_on = want_on;
        }
        if (a->is_hexapod)
            for (int leg = 0; leg < NUM_LEGS; leg++)
                for (int j = 0; j < JOINTS_PER_LEG; j++)
                    a->d->ctrl[JOINTS_PER_LEG * leg + j] = q[leg][j];
        mj_step(a->m, a->d);
        sim_unlock();

        /* 3. Deadline bookkeeping, then sleep until the next 1 ms tick. */
        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
