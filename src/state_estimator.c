/*
 * state_estimator.c - Reads the MuJoCo sensors and publishes the robot
 * state for the other threads: measured joint angles, servo torques, and
 * the height of the hips above the feet from forward kinematics.
 *
 * Each cycle: copy the raw sensors under sim_mutex (short), release it,
 * compute outside the lock, then publish under the rwlock. Never two
 * locks held together.
 */
#include "state_estimator.h"

#include <stdio.h>

#include "common.h"
#include "kinematics.h"
#include "rt_utils.h"
#include "shared_state.h"

/* sensordata addresses, found by name in estimator_init(). Written before
 * the thread is created and only read afterwards: no lock needed
 * (pthread_create orders the memory accesses). */
static int adr_q[NUM_JOINTS];

static int sensor_adr(const mjModel *m, const char *name)
{
    int id = mj_name2id(m, mjOBJ_SENSOR, name);
    if (id < 0) {
        fprintf(stderr, "estimator: sensor '%s' not found\n", name);
        return -1;
    }
    return (int)m->sensor_adr[id];
}

int estimator_init(const mjModel *m)
{
    static const char *seg[JOINTS_PER_LEG] = { "coxa", "femur", "tibia" };
    char name[32];
    int bad = 0;

    for (int leg = 0; leg < NUM_LEGS; leg++)
        for (int j = 0; j < JOINTS_PER_LEG; j++) {
            snprintf(name, sizeof(name), "leg%d_%s_pos", leg, seg[j]);
            bad |= (adr_q[JOINTS_PER_LEG * leg + j] = sensor_adr(m, name)) < 0;
        }
    return bad ? -1 : 0;
}

void *estimator_thread(void *arg)
{
    const physics_args_t *a = arg;
    const mjData *d = a->d;           /* read only, under sim_mutex */
    rt_period_t period;

    rt_period_start(&period, NSEC_PER_SEC / ESTIMATOR_HZ, TASK_ESTIMATOR);

    while (shared_running()) {
        robot_state_t s;

        /* 1. Copy the raw data: the only part under sim_mutex. */
        sim_lock();
        for (int i = 0; i < NUM_JOINTS; i++) {
            s.q[i]      = d->sensordata[adr_q[i]];
            s.torque[i] = d->actuator_force[i];
        }
        sim_unlock();

        /* 2. Proprioceptive height: forward kinematics of the measured
         *    angles. The leg frame only rotates about z, so -foot.z is the
         *    hip height above the foot. */
        for (int leg = 0; leg < NUM_LEGS; leg++)
            s.leg_height[leg] = -leg_fk(s.q + JOINTS_PER_LEG * leg).z;

        /* 3. Publish (write lock), then deadline bookkeeping. */
        robot_state_write(&s);
        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
