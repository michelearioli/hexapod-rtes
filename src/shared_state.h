/*
 * shared_state.h - Every resource shared between threads, each with its
 * own protection, accessed only through these functions.
 *
 * Lock rule: no function here takes two locks, and no caller holds a lock
 * while calling another of these functions (except sim_lock(), see below).
 * Deadlock is therefore impossible by construction.
 */
#ifndef SHARED_STATE_H
#define SHARED_STATE_H

#include <time.h>

#include "gait.h"

/* Initialize every lock. Call once in main, before creating threads. */
void shared_init(void);

/* Common time origin of every periodic thread. main sets it a little in
 * the future BEFORE creating the threads (pthread_create orders the
 * memory accesses, so no lock is needed); every thread sleeps until it.
 * All first releases at the same instant: synchronous release, the worst
 * case (critical instant) of the response time analysis. */
void            start_time_set(long delay_ns);
struct timespec start_time_get(void);

/* ---- Program running flag (atomic, no lock) --------------------------- */
int  shared_running(void);
void shared_stop(void);

/* ---- Simulation: mjModel/mjData, protected by sim_mutex ---------------
 * Mutex with PTHREAD_PRIO_INHERIT: the main thread (SCHED_OTHER) also
 * takes it to update the scene; while it holds it, it inherits the
 * priority of the physics thread waiting for it. Keep sections short and
 * never call other shared_state functions while holding it. */
void sim_lock(void);
void sim_unlock(void);

/* ---- Velocity command: keyboard (main) -> control, mutex --------------- */
void       cmd_set(body_cmd_t cmd);
body_cmd_t cmd_get(void);

/* ---- Reset requests: main -> every owner (atomics) ----------------------
 * One flag per consumer: each thread resets only what it owns and takes
 * its own flag (physics: mjData; gait controller: gait state; supervisor: the
 * state machine; monitor: the battery).
 *   key R -> reset_request_faults(): supervisor + battery
 *   key T -> reset_request_all():    also MuJoCo and the gait */
enum { RESET_PHYSICS = 0, RESET_GAIT, RESET_SUPERVISOR, RESET_BATTERY,
       RESET_COUNT };
void reset_request_faults(void);
void reset_request_all(void);
int  reset_take(int who);       /* 1 once per request, then 0 */
int  reset_pending(int who);    /* look without taking */

/* ---- Injected faults: main (keyboard) -> threads that apply them, mutex -
 * main is the only writer. Each thread reads the copy and applies only
 * what concerns it. The supervisor never reads this: it must discover
 * the faults from the sensors. */
typedef struct {
    int battery_fast;      /* B: accelerated drain (applied by the monitor) */
    int cpu_overload;      /* L: load thread at high priority (applied by
                              the load thread itself) */
    unsigned broken_legs;  /* 1-6: bit i = leg i has no torque (physics) */
} faults_t;

void     faults_set(const faults_t *f);
faults_t faults_get(void);

/* ---- Battery: monitor -> supervisor, main (mutex) ------------------------
 * Charge 0..1. This mutex is the priority-inversion resource: the monitor
 * keeps it for hold_ns of CPU time (a slow update, e.g. a fuel gauge read
 * over a slow bus), with PTHREAD_PRIO_INHERIT if USE_PRIORITY_INHERITANCE.
 * battery_get() is what the supervisor waits on. */
void   battery_set(double level, long hold_ns);
double battery_get(void);

/* ---- System state: supervisor -> everyone (rwlock) ----------------------
 * One writer (supervisor, 50 Hz), read by the gait controller, the
 * physics and main (overlay). */
typedef enum {
    MODE_NORMAL = 0,       /* full performance */
    MODE_DEGRADED,         /* keeps working, reduced performance */
    MODE_EMERGENCY,        /* serious fault: sitting down */
    MODE_SEATED            /* sat down: only a reset leaves this mode */
} sys_mode_t;

/* Causes detected by the supervisor (bit mask): why we are in `mode`. */
enum {
    CAUSE_BATTERY_LOW      = 1u << 0,
    CAUSE_BATTERY_CRITICAL = 1u << 1,
    CAUSE_OVERLOAD         = 1u << 2,
    CAUSE_LEG_BROKEN       = 1u << 3
};

/* Commands for the other threads, not only the mode: each consumer does
 * what a field says without having to know the state machine. */
typedef struct {
    sys_mode_t mode;
    unsigned   causes;         /* CAUSE_* bits */
    double     speed_scale;    /* 0..1, applied to the command limits */
    int        sit;            /* gait controller: stop, then sit down */
    int        servos_off;     /* physics: zero torque on every joint */
    unsigned   broken_legs;    /* detected: bit i = leg i broken, no
                                  longer commanded by the controller */
} system_state_t;

void system_state_write(const system_state_t *s);
void system_state_read(system_state_t *s);
const char *sys_mode_name(sys_mode_t mode);

/* ---- Joint targets: gait controller -> physics, supervisor (mutex) ------
 * The 18 servo targets, copied in and out as a whole: a reader never
 * sees half of the legs of one cycle and half of the next. */
void joint_targets_set(const double q[NUM_JOINTS]);
void joint_targets_get(double q[NUM_JOINTS]);

/* ---- Robot state: estimator -> supervisor, monitor (rwlock) -------------
 * One writer at 200 Hz, several readers. The whole struct is copied in
 * and out under the lock, so a reader never sees half of an update. The
 * lock prefers writers: a steady flow of readers cannot starve the
 * estimator. */
typedef struct {
    double time;                       /* simulated time of the sample (s) */
    struct timespec stamp;             /* CLOCK_MONOTONIC of the sample */
    double roll, pitch;                /* torso attitude from the IMU (rad) */
    double gyro[3];                    /* torso angular velocity (rad/s) */
    double q[NUM_JOINTS];              /* measured joint angles (rad) */
    double torque[NUM_JOINTS];         /* servo torques (Nm) */
    double foot_force[NUM_LEGS];       /* touch sensors (N), 0 = in the air */
    int    feet_down;                  /* feet with foot_force > 0 */
    double leg_height[NUM_LEGS];       /* hip above each foot, from the
                                          measured angles + FK (m) */
} robot_state_t;

void robot_state_write(const robot_state_t *s);
void robot_state_read(robot_state_t *s);

/* Mean hip height over the legs NOT in skip_mask (the broken ones): a
 * broken leg hangs or folds anywhere, it says nothing about the body. */
static inline double robot_leg_height(const robot_state_t *s, unsigned skip_mask)
{
    double sum = 0.0;
    int n = 0;
    for (int leg = 0; leg < NUM_LEGS; leg++)
        if (!(skip_mask & (1u << leg))) {
            sum += s->leg_height[leg];
            n++;
        }
    return n ? sum / n : 0.0;
}

/* ---- Thread health: each periodic thread -> supervisor/overlay ---------
 * One mutex per task: tasks never contend with each other. */
enum {
    TASK_PHYSICS = 0,
    TASK_GAIT,
    TASK_ESTIMATOR,
    TASK_SUPERVISOR,
    TASK_MONITOR,
    TASK_LOAD,
    TASK_COUNT
};

typedef struct {
    long cycles;          /* jobs completed */
    long misses;          /* jobs that ended after their deadline */
    long skipped;         /* periods skipped after an overrun */
    long last_resp_ns;    /* response time of the last job */
    long max_resp_ns;     /* worst response time since start */
    long max_wait_ns;     /* worst time blocked on a lock */
    long max_latency_ns;  /* worst release latency (wake-up delay) */
} task_health_t;

void          health_report_job(int task, long response_ns, int missed);
void          health_report_skipped(int task, long periods);
void          health_report_wait(int task, long wait_ns);
void          health_report_latency(int task, long latency_ns);
task_health_t health_get(int task);
const char   *task_name(int task);      /* "physics", "gait", ... */

#endif /* SHARED_STATE_H */
