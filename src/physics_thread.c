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

/* Push on the torso: force along the body's left axis (y) and a torque
 * about -x, which tilts the top of the body towards +y, the same way as
 * the force (a force on the top, r = z, gives r x F = z x y = -x).
 * xfrc_applied is [force, torque], world frame, at the body's center of
 * mass. */
static void set_push(mjData *d, int body, int on)
{
    mjtNum *f = d->xfrc_applied + 6 * body;
    mju_zero(f, 6);
    if (!on)
        return;
    const mjtNum *R = d->xmat + 9 * body;   /* body axes = columns */
    mjtNum x[3] = { R[0], R[3], R[6] };
    mjtNum y[3] = { R[1], R[4], R[7] };
    mju_scl3(f, y, PUSH_FORCE);
    mju_scl3(f + 3, x, -PUSH_TORQUE);
}

void *physics_thread(void *arg)
{
    const physics_args_t *a = arg;
    rt_period_t period;
    double q[NUM_LEGS][JOINTS_PER_LEG];
    unsigned servos_on = ALL_LEGS;      /* legs with servos on (bit mask) */
    unsigned push_seen = 0;             /* last push_count handled */
    int push_left = 0;                  /* steps of push still to apply */
    int torso = mj_name2id(a->m, mjOBJ_BODY, "torso");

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
        faults_t f = faults_get();
        /* A leg is powered unless the supervisor switched every servo off
         * (empty battery) or the leg is broken (fault 1-6). */
        unsigned want_on = sys.servos_off ? 0u : (ALL_LEGS & ~f.broken_legs);
        if (f.push_count != push_seen) {        /* a new P press */
            push_seen = f.push_count;
            push_left = (int)(PUSH_DURATION * PHYSICS_HZ);
        }
        if (a->is_hexapod)
            for (int leg = 0; leg < NUM_LEGS; leg++)
                leg_angles_get(leg, q[leg]);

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
            push_left = 0;
        }
        if (a->is_hexapod && want_on != servos_on) {
            for (int leg = 0; leg < NUM_LEGS; leg++)  /* only on a change */
                if ((want_on ^ servos_on) & (1u << leg))
                    set_leg_servos(a->m, leg, (want_on >> leg) & 1u);
            servos_on = want_on;
        }
        if (a->is_hexapod) {
            for (int leg = 0; leg < NUM_LEGS; leg++)
                for (int j = 0; j < JOINTS_PER_LEG; j++)
                    a->d->ctrl[JOINTS_PER_LEG * leg + j] = q[leg][j];
            set_push(a->d, torso, push_left > 0);
            if (push_left > 0)
                push_left--;
        }
        mj_step(a->m, a->d);
        sim_unlock();
        health_report_wait(TASK_PHYSICS, timespec_diff_ns(&t1, &t0));

        /* 3. Deadline bookkeeping, then sleep until the next 1 ms tick. */
        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
