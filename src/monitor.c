/* monitor.c - Battery model fed by the servo torques, 5 Hz, priority 10. */
#include "monitor.h"

#include <math.h>

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

void *monitor_thread(void *arg)
{
    (void)arg;
    const double dt = 1.0 / MONITOR_HZ;
    double level = 1.0;
    rt_period_t period;

    rt_period_start(&period, NSEC_PER_SEC / MONITOR_HZ, TASK_MONITOR);

    while (shared_running()) {
        robot_state_t rs;
        robot_state_read(&rs);
        faults_t f = faults_get();
        /* Publish, then acknowledge: until then the supervisor ignores the level. */
        if (reset_pending(RESET_BATTERY)) {
            level = 1.0;
            battery_set(level, 0);
            reset_take(RESET_BATTERY);
        }

        double tau = 0.0;
        for (int i = 0; i < NUM_JOINTS; i++)
            tau += fabs(rs.torque[i]);
        double drain = BATTERY_DRAIN_IDLE + BATTERY_DRAIN_TORQUE * tau;
        if (f.battery_fast)
            drain *= BATTERY_FAST_FACTOR;
        level = fmax(0.0, level - drain * dt);

        battery_set(level, MONITOR_HOLD_NS);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
