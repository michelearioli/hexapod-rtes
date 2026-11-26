/*
 * physics_thread.c - Physics bound to real time: one mj_step() of 1 ms
 * every 1 ms period, whatever the other threads do. If a leg is late,
 * the physics keeps going with the last angles it received.
 *
 * Only this thread writes mjData. Desired angles arrive through the
 * shared buffer (one mutex per leg) and are copied into ctrl[] here.
 */
#include "physics_thread.h"

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

void *physics_thread(void *arg)
{
    const physics_args_t *a = arg;
    rt_period_t period;
    double q[NUM_LEGS][JOINTS_PER_LEG];

    start_barrier_wait();               /* every thread exists */
    rt_period_start(&period, NSEC_PER_SEC / PHYSICS_HZ, TASK_PHYSICS);

    while (shared_running()) {
        /* 1. Read the other shared resources BEFORE taking sim_mutex:
         *    never two locks held together. One leg lock at a time. */
        int do_reset = reset_take(RESET_PHYSICS);
        if (a->is_hexapod)
            for (int leg = 0; leg < NUM_LEGS; leg++)
                leg_angles_get(leg, q[leg]);

        /* 2. Critical section on mjData: as short as possible. */
        sim_lock();
        if (do_reset && a->m->nkey > 0) {
            mj_resetDataKeyframe(a->m, a->d, 0);
            mj_forward(a->m, a->d);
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
