/*
 * monitor.c - Battery model and CSV telemetry.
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
 *
 * Telemetry: one CSV row per cycle (5 Hz) in logs/. Writing a file can
 * block (disk, page cache): that is why it happens here, in the lowest
 * priority thread, and never in a control thread. stdio buffers the rows,
 * so the actual write() happens only every few seconds.
 */
#include "monitor.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

/* logs/run_<date>_<time>_<fifo|other>_<pi|nopi>.csv: the file name says
 * which configuration produced it. NULL (with a warning) on failure: the
 * robot keeps working without telemetry. */
static FILE *log_open(void)
{
    char stamp[32], path[256];
    time_t now = time(NULL);
    struct tm tm;
    strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", localtime_r(&now, &tm));
    snprintf(path, sizeof(path), "%s/run_%s_%s_%s.csv", LOG_DIR, stamp,
             strcmp(rt_policy_name(), "SCHED_FIFO") == 0 ? "fifo" : "other",
             USE_PRIORITY_INHERITANCE ? "pi" : "nopi");
    FILE *f = fopen(path, "w");
    if (!f) {
        perror("WARNING: telemetry file");
        return NULL;
    }
    printf("Telemetry: %s\n", path);

    fprintf(f, "wall_s,sim_s,mode,causes,broken_legs,battery,"
               "roll_deg,pitch_deg,height_m");
    for (int t = 0; t < TASK_COUNT; t++)
        fprintf(f, ",%s_missed,%s_max_resp_us,%s_max_wait_us",
                task_name(t), task_name(t), task_name(t));
    fputc('\n', f);
    return f;
}

/* One row: robot, supervisor decision, and the health of every task.
 * Task values are cumulative (missed) or worst so far (max). */
static void log_row(FILE *f, const robot_state_t *rs, double level,
                    const struct timespec *t0)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    system_state_t sys;
    system_state_read(&sys);

    fprintf(f, "%.3f,%.3f,%s,%u,%u,%.4f,%.2f,%.2f,%.4f",
            timespec_diff_ns(&now, t0) / 1e9, rs->time, sys_mode_name(sys.mode),
            sys.causes, sys.broken_legs, level,
            rs->roll * 180.0 / M_PI, rs->pitch * 180.0 / M_PI, rs->height);
    for (int t = 0; t < TASK_COUNT; t++) {
        task_health_t h = health_get(t);          /* one lock at a time */
        fprintf(f, ",%ld,%.0f,%.0f", h.misses, h.max_resp_ns / 1e3,
                h.max_wait_ns / 1e3);
    }
    fputc('\n', f);
}

void *monitor_thread(void *arg)
{
    (void)arg;
    const double dt = 1.0 / MONITOR_HZ;   /* nominal period (s) */
    double level = 1.0;                   /* owned by this thread */
    rt_period_t period;
    FILE *log = log_open();       /* before the start: may be slow */

    start_barrier_wait();
    rt_period_start(&period, NSEC_PER_SEC / MONITOR_HZ, TASK_MONITOR);
    const struct timespec t0 = period.release;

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

        /* 4. Telemetry, after the battery lock is released. */
        if (log)
            log_row(log, &rs, level, &t0);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    if (log)
        fclose(log);              /* flushes the last rows */
    return NULL;
}
