/*
 * state_estimator.c - Reads the MuJoCo sensors and publishes the robot
 * state for the other threads.
 *
 * No filter: MuJoCo's IMU (framequat) already gives a clean orientation,
 * so the "estimation" is a conversion quaternion -> roll/pitch. On a real
 * robot this is where an attitude filter (e.g. Mahony) would go.
 *
 * Each cycle: copy the raw sensors under sim_mutex (short), release it,
 * compute outside the lock, then publish under the rwlock. Never two
 * locks held together.
 */
#include "state_estimator.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "common.h"
#include "kinematics.h"
#include "rt_utils.h"
#include "shared_state.h"

/* sensordata addresses, found by name in estimator_init(). Written before
 * the thread is created and only read afterwards: no lock needed
 * (pthread_create orders the memory accesses). */
static int adr_quat, adr_gyro;
static int adr_q[NUM_JOINTS];
static int adr_touch[NUM_LEGS];
static int torso_id;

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

    bad |= (adr_quat = sensor_adr(m, "imu_quat")) < 0;
    bad |= (adr_gyro = sensor_adr(m, "imu_gyro")) < 0;
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        for (int j = 0; j < JOINTS_PER_LEG; j++) {
            snprintf(name, sizeof(name), "leg%d_%s_pos", leg, seg[j]);
            bad |= (adr_q[JOINTS_PER_LEG * leg + j] = sensor_adr(m, name)) < 0;
        }
        snprintf(name, sizeof(name), "leg%d_touch", leg);
        bad |= (adr_touch[leg] = sensor_adr(m, name)) < 0;
    }
    torso_id = mj_name2id(m, mjOBJ_BODY, "torso");
    bad |= torso_id < 0;
    return bad ? -1 : 0;
}

/* Unit quaternion (w, x, y, z) -> roll (about x) and pitch (about y),
 * ZYX convention. asin argument clamped against rounding. */
static void quat_to_roll_pitch(const double qt[4], double *roll, double *pitch)
{
    double w = qt[0], x = qt[1], y = qt[2], z = qt[3];
    double s = 2.0 * (w * y - z * x);
    *roll  = atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    *pitch = asin(s > 1.0 ? 1.0 : (s < -1.0 ? -1.0 : s));
}

void *estimator_thread(void *arg)
{
    const physics_args_t *a = arg;
    const mjData *d = a->d;           /* read only, under sim_mutex */
    rt_period_t period;

    /* Peak hold. The supervisor samples the state every 20 ms, this
     * thread every 5 ms: a short spike between two supervisor reads
     * would be lost. So we publish the max of the last 4 samples, which
     * covers exactly one supervisor period. */
    enum { WIN = ESTIMATOR_HZ / SUPERVISOR_HZ };
    double rate[WIN] = { 0 };
    int k = 0;

    start_barrier_wait();               /* every thread exists */
    rt_period_start(&period, NSEC_PER_SEC / ESTIMATOR_HZ, TASK_ESTIMATOR);

    while (shared_running()) {
        robot_state_t s;
        double quat[4];

        /* 1. Copy the raw data: the only part under sim_mutex. */
        sim_lock();
        s.time = d->time;
        memcpy(quat, d->sensordata + adr_quat, sizeof(quat));
        memcpy(s.gyro, d->sensordata + adr_gyro, sizeof(s.gyro));
        for (int i = 0; i < NUM_JOINTS; i++) {
            s.q[i]      = d->sensordata[adr_q[i]];
            s.torque[i] = d->actuator_force[i];
        }
        for (int leg = 0; leg < NUM_LEGS; leg++)
            s.foot_force[leg] = d->sensordata[adr_touch[leg]];
        s.height = d->xpos[3 * torso_id + 2];
        sim_unlock();

        /* 2. Compute outside the lock. */
        clock_gettime(CLOCK_MONOTONIC, &s.stamp);
        quat_to_roll_pitch(quat, &s.roll, &s.pitch);
        rate[k] = hypot(s.gyro[0], s.gyro[1]);  /* roll, pitch rate */
        k = (k + 1) % WIN;
        s.gyro_peak = 0.0;
        for (int i = 0; i < WIN; i++)
            s.gyro_peak = fmax(s.gyro_peak, rate[i]);
        s.feet_down  = 0;
        s.leg_height = 0.0;
        for (int leg = 0; leg < NUM_LEGS; leg++) {
            s.feet_down += s.foot_force[leg] > 0.0;
            /* Proprioceptive height: forward kinematics of the measured
             * angles. The leg frame only rotates about z, so -foot.z is
             * the hip height above the foot. */
            s.leg_height -= leg_fk(s.q + JOINTS_PER_LEG * leg).z / NUM_LEGS;
        }

        /* 3. Publish (write lock), then deadline bookkeeping. */
        robot_state_write(&s);
        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
