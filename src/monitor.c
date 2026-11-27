/*
 * monitor.c - Battery model, and in phase 6 the CSV telemetry.
 *
 * The battery is not part of MuJoCo: it is a simple energy model fed by
 * the servo torques measured by the estimator. More torque (walking,
 * carrying the body on few legs) drains it faster. Fault B multiplies
 * the drain, so a whole discharge fits in a demo.
 *
 * Lowest priority (10): nothing here is urgent, a battery level that is
 * 200 ms old is still good enough for the supervisor.
 *
 * Priority inversion: publishing the level is a slow operation that keeps
 * the battery mutex for MONITOR_HOLD_NS of CPU time (see common.h).
 */
#include "monitor.h"

#include <math.h>

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

void *monitor_thread(void *arg)
{
    (void)arg;
    const double dt = 1.0 / MONITOR_HZ;   /* nominal period (s) */
    double level = 1.0;                   /* owned by this thread */
    rt_period_t period;

    start_barrier_wait();
    rt_period_start(&period, NSEC_PER_SEC / MONITOR_HZ, TASK_MONITOR);

    while (shared_running()) {
        /* 1. Inputs, one lock at a time. */
        robot_state_t rs;
        robot_state_read(&rs);
        faults_t f = faults_get();
        /* R/T: "battery swapped". Publish the new level FIRST, then
         * acknowledge: while the flag is still set, the supervisor knows
         * the published level is old and ignores it (see supervisor.c). */
        if (reset_pending(RESET_BATTERY)) {
            level = 1.0;
            battery_set(level, 0);        /* fast: no inversion here */
            reset_take(RESET_BATTERY);
        }

        /* 2. Energy model: idle drain + drain proportional to torque. */
        double tau = 0.0;
        for (int i = 0; i < NUM_JOINTS; i++)
            tau += fabs(rs.torque[i]);
        double drain = BATTERY_DRAIN_IDLE + BATTERY_DRAIN_TORQUE * tau;
        if (f.battery_fast)
            drain *= BATTERY_FAST_FACTOR;
        level = fmax(0.0, level - drain * dt);

        /* 3. Publish: the long critical section. */
        battery_set(level, MONITOR_HOLD_NS);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
