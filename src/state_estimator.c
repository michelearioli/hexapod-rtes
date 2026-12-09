/* state_estimator.c - Measured joint angles, torques and leg heights (FK),
 * 200 Hz, priority 60. */
#include "state_estimator.h"

#include <stdio.h>

#include "common.h"
#include "kinematics.h"
#include "rt_utils.h"
#include "shared_state.h"

/* Written before the thread exists, then read only: no lock. */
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
    const mjData *d = a->d;
    rt_period_t period;

    rt_period_start(&period, NSEC_PER_SEC / ESTIMATOR_HZ, TASK_ESTIMATOR);

    while (shared_running()) {
        robot_state_t s;

        /* Only the copy under sim_mutex, the math outside. */
        sim_lock();
        for (int i = 0; i < NUM_JOINTS; i++) {
            s.q[i]      = d->sensordata[adr_q[i]];
            s.torque[i] = d->actuator_force[i];
        }
        sim_unlock();

        for (int leg = 0; leg < NUM_LEGS; leg++)
            s.leg_height[leg] = -leg_fk(s.q + JOINTS_PER_LEG * leg).z;

        robot_state_write(&s);
        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
