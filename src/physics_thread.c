/*
 * physics_thread.c - Physics bound to real time: one mj_step() of 1 ms
 * every 1 ms period, whatever the other threads do. If the controller is late,
 * the physics keeps going with the last targets it received.
 *
 * Only this thread writes mjData. The joint targets of the gait
 * controller arrive through a shared buffer and are copied into ctrl[].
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

#define ALL_LEGS ((1u << NUM_LEGS) - 1)

/* Turn the 3 servos of one leg on or off. Called under sim_mutex. */
static void set_leg_servos(mjModel *m, int leg, int on)
{
    for (int j = 0; j < JOINTS_PER_LEG; j++) {
        int i = JOINTS_PER_LEG * leg + j;
        m->actuator_gainprm[mjNGAIN * i + 0] = on ? servo_kp[i] : 0.0;
        m->actuator_biasprm[mjNBIAS * i + 1] = on ? -servo_kp[i] : 0.0;
    }
}

void *physics_thread(void *arg)
{
    const physics_args_t *a = arg;
    rt_period_t period;
    double q[NUM_JOINTS];
    unsigned servos_on = ALL_LEGS;      /* legs with servos on (bit mask) */

    if (a->is_hexapod)
        for (int i = 0; i < NUM_JOINTS; i++)
            servo_kp[i] = a->m->actuator_gainprm[mjNGAIN * i + 0];

    rt_period_start(&period, NSEC_PER_SEC / PHYSICS_HZ, TASK_PHYSICS);

    while (shared_running()) {
        /* 1. Read the other shared resources BEFORE taking sim_mutex:
         *    never two locks held together. */
        int do_reset = reset_take(RESET_PHYSICS);
        system_state_t sys;
        system_state_read(&sys);
        faults_t f = faults_get();
        /* A leg is powered unless the supervisor switched every servo off
         * (empty battery) or the leg is broken (fault 1-6). */
        unsigned want_on = sys.servos_off ? 0u : (ALL_LEGS & ~f.broken_legs);
        if (a->is_hexapod)
            joint_targets_get(q);

        /* 2. Critical section on mjData: as short as possible. The time
         *    spent waiting for the lock (held by main or the estimator)
         *    is measured: it is blocking, part of the response time. */
        struct timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        sim_lock();
        clock_gettime(CLOCK_MONOTONIC, &t1);
        if (do_reset && a->m->nkey > 0) {
            mj_resetDataKeyframe(a->m, a->d, 0);
            mj_forward(a->m, a->d);
        }
        if (a->is_hexapod && want_on != servos_on) {
            for (int leg = 0; leg < NUM_LEGS; leg++)  /* only on a change */
                if ((want_on ^ servos_on) & (1u << leg))
                    set_leg_servos(a->m, leg, (want_on >> leg) & 1u);
            servos_on = want_on;
        }
        if (a->is_hexapod)
            for (int i = 0; i < NUM_JOINTS; i++)
                a->d->ctrl[i] = q[i];
        mj_step(a->m, a->d);
        sim_unlock();
        health_report_wait(TASK_PHYSICS, timespec_diff_ns(&t1, &t0));

        /* 3. Deadline bookkeeping, then sleep until the next 1 ms tick. */
        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
