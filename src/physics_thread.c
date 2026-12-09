/* physics_thread.c - One mj_step of 1 ms every 1 ms, priority 80, own core.
 * If the controller is late, it keeps the last targets. */
#include "physics_thread.h"

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

static double servo_kp[NUM_JOINTS];

#define ALL_LEGS ((1u << NUM_LEGS) - 1)

/* Position servo force = kp*ctrl - kp*qpos: kp = 0 on both terms gives zero torque. */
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
    unsigned servos_on = ALL_LEGS;

    for (int i = 0; i < NUM_JOINTS; i++)
        servo_kp[i] = a->m->actuator_gainprm[mjNGAIN * i + 0];

    rt_period_start(&period, NSEC_PER_SEC / PHYSICS_HZ, TASK_PHYSICS);

    while (shared_running()) {
        /* Read everything else before sim_lock: never two locks at once. */
        int do_reset = reset_take(RESET_PHYSICS);
        system_state_t sys;
        system_state_read(&sys);
        faults_t f = faults_get();
        unsigned want_on = sys.servos_off ? 0u : (ALL_LEGS & ~f.broken_legs);
        joint_targets_get(q);

        sim_lock();
        if (do_reset) {
            mj_resetDataKeyframe(a->m, a->d, 0);
            mj_forward(a->m, a->d);
        }
        if (want_on != servos_on) {
            for (int leg = 0; leg < NUM_LEGS; leg++)
                if ((want_on ^ servos_on) & (1u << leg))
                    set_leg_servos(a->m, leg, (want_on >> leg) & 1u);
            servos_on = want_on;
        }
        for (int i = 0; i < NUM_JOINTS; i++)
            a->d->ctrl[i] = q[i];
        mj_step(a->m, a->d);
        sim_unlock();

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
