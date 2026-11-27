/*
 * shared_state.c - Shared resources and their protection.
 */
#include "shared_state.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>

#include "rt_utils.h"

/* ---- Flags: atomics -----------------------------------------------------
 * A plain int read in a loop by another thread may be cached in a
 * register by the compiler and never seen to change; it is also a data
 * race (undefined behaviour in C11). atomic_int fixes both, with no lock. */
static atomic_int running = 1;
static atomic_int reset_flag[RESET_COUNT];

int  shared_running(void) { return atomic_load(&running); }
void shared_stop(void)    { atomic_store(&running, 0); }

void reset_request_faults(void)
{
    atomic_store(&reset_flag[RESET_SUPERVISOR], 1);
    atomic_store(&reset_flag[RESET_BATTERY], 1);
}

void reset_request_all(void)
{
    for (int i = 0; i < RESET_COUNT; i++)
        atomic_store(&reset_flag[i], 1);
}

int reset_take(int who)    { return atomic_exchange(&reset_flag[who], 0); }
int reset_pending(int who) { return atomic_load(&reset_flag[who]); }

/* ---- Locks and data -------------------------------------------------------- */
static pthread_mutex_t sim_mutex;
static pthread_mutex_t cmd_mutex;
static pthread_mutex_t angle_mutex[NUM_LEGS];
static pthread_mutex_t health_mutex[TASK_COUNT];
static pthread_barrier_t barrier_a, barrier_b, barrier_start;
static pthread_mutex_t   fault_mutex, battery_mutex;
static pthread_rwlock_t  state_rwlock, system_rwlock;
static robot_state_t     robot_state;
static faults_t          faults;                    /* all zero: no fault */
static double            battery = 1.0;             /* full */
static system_state_t    system_state = { MODE_NORMAL, 0, 1.0, 0, 0, 0 };

static body_cmd_t    cmd;
static double        angles[NUM_LEGS][JOINTS_PER_LEG];
static gait_cycle_t  cycle;           /* written before A, read A..B */
static task_health_t health[TASK_COUNT];

/* Mutex with optional priority inheritance. Errors here are programming
 * errors (or a libc without PI support): stop immediately. */
static void mutex_init(pthread_mutex_t *mtx, int inherit)
{
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    if (inherit && pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT)) {
        fprintf(stderr, "PTHREAD_PRIO_INHERIT not supported\n");
        exit(EXIT_FAILURE);
    }
    pthread_mutex_init(mtx, &a);
    pthread_mutexattr_destroy(&a);
}

void shared_init(void)
{
    mutex_init(&sim_mutex, 1);     /* main (non-RT) and physics share it */
    mutex_init(&cmd_mutex, 0);
    for (int i = 0; i < NUM_LEGS; i++)
        mutex_init(&angle_mutex[i], 0);
    for (int i = 0; i < TASK_COUNT; i++)
        mutex_init(&health_mutex[i], 0);
    mutex_init(&fault_mutex, 0);
    mutex_init(&battery_mutex, USE_PRIORITY_INHERITANCE);

    /* glibc's rwlock prefers readers by default: with readers arriving
     * continuously the writer could wait forever. Ask for writers first. */
    pthread_rwlockattr_t ra;
    pthread_rwlockattr_init(&ra);
    pthread_rwlockattr_setkind_np(&ra,
                                  PTHREAD_RWLOCK_PREFER_WRITER_NONRECURSIVE_NP);
    pthread_rwlock_init(&state_rwlock, &ra);
    pthread_rwlock_init(&system_rwlock, &ra);
    pthread_rwlockattr_destroy(&ra);

    /* coordinator + 6 legs meet at both barriers */
    pthread_barrier_init(&barrier_a, NULL, 1 + NUM_LEGS);
    pthread_barrier_init(&barrier_b, NULL, 1 + NUM_LEGS);
}

void start_barrier_init(int participants)
{
    pthread_barrier_init(&barrier_start, NULL, participants);
}

void start_barrier_wait(void) { pthread_barrier_wait(&barrier_start); }

static struct timespec start_time;   /* written before the barrier only */

void start_time_set(long delay_ns)
{
    clock_gettime(CLOCK_MONOTONIC, &start_time);
    start_time.tv_nsec += delay_ns;
    while (start_time.tv_nsec >= 1000000000L) {
        start_time.tv_nsec -= 1000000000L;
        start_time.tv_sec++;
    }
}

struct timespec start_time_get(void) { return start_time; }

/* ---- Simulation ---------------------------------------------------------- */
void sim_lock(void)   { pthread_mutex_lock(&sim_mutex); }
void sim_unlock(void) { pthread_mutex_unlock(&sim_mutex); }

/* ---- Velocity command (last value wins) ------------------------------------ */
void cmd_set(body_cmd_t c)
{
    pthread_mutex_lock(&cmd_mutex);
    cmd = c;
    pthread_mutex_unlock(&cmd_mutex);
}

body_cmd_t cmd_get(void)
{
    pthread_mutex_lock(&cmd_mutex);
    body_cmd_t c = cmd;          /* copy the whole struct: consistent */
    pthread_mutex_unlock(&cmd_mutex);
    return c;
}

/* ---- Desired joint angles ---------------------------------------------------- */
void leg_angles_set(int leg, const double q[JOINTS_PER_LEG])
{
    pthread_mutex_lock(&angle_mutex[leg]);
    for (int j = 0; j < JOINTS_PER_LEG; j++)
        angles[leg][j] = q[j];
    pthread_mutex_unlock(&angle_mutex[leg]);
}

void leg_angles_get(int leg, double q[JOINTS_PER_LEG])
{
    pthread_mutex_lock(&angle_mutex[leg]);
    for (int j = 0; j < JOINTS_PER_LEG; j++)
        q[j] = angles[leg][j];
    pthread_mutex_unlock(&angle_mutex[leg]);
}

/* ---- Gait cycle (ordered by the barriers, no lock) -------------------------- */
void cycle_publish(const gait_cycle_t *c) { cycle = *c; }
void cycle_read(gait_cycle_t *c)          { *c = cycle; }

void cycle_barrier_a(void) { pthread_barrier_wait(&barrier_a); }
void cycle_barrier_b(void) { pthread_barrier_wait(&barrier_b); }

/* ---- Robot state (one writer, many readers) ---------------------------------- */
void robot_state_write(const robot_state_t *s)
{
    pthread_rwlock_wrlock(&state_rwlock);
    robot_state = *s;
    pthread_rwlock_unlock(&state_rwlock);
}

void robot_state_read(robot_state_t *s)
{
    pthread_rwlock_rdlock(&state_rwlock);   /* readers run in parallel */
    *s = robot_state;
    pthread_rwlock_unlock(&state_rwlock);
}

/* ---- Injected faults ---------------------------------------------------------- */
void faults_set(const faults_t *f)
{
    pthread_mutex_lock(&fault_mutex);
    faults = *f;
    pthread_mutex_unlock(&fault_mutex);
}

faults_t faults_get(void)
{
    pthread_mutex_lock(&fault_mutex);
    faults_t f = faults;
    pthread_mutex_unlock(&fault_mutex);
    return f;
}

/* ---- Battery ------------------------------------------------------------------ */
void battery_set(double level, long hold_ns)
{
    pthread_mutex_lock(&battery_mutex);
    rt_busy_cpu(hold_ns);           /* the long critical section */
    battery = level;
    pthread_mutex_unlock(&battery_mutex);
}

double battery_get(void)
{
    pthread_mutex_lock(&battery_mutex);
    double level = battery;
    pthread_mutex_unlock(&battery_mutex);
    return level;
}

/* ---- System state ------------------------------------------------------------- */
void system_state_write(const system_state_t *s)
{
    pthread_rwlock_wrlock(&system_rwlock);
    system_state = *s;
    pthread_rwlock_unlock(&system_rwlock);
}

void system_state_read(system_state_t *s)
{
    pthread_rwlock_rdlock(&system_rwlock);
    *s = system_state;
    pthread_rwlock_unlock(&system_rwlock);
}

const char *sys_mode_name(sys_mode_t mode)
{
    static const char *name[] = { "NORMAL", "DEGRADED", "EMERGENCY", "SEATED" };
    return ((unsigned)mode <= MODE_SEATED) ? name[mode] : "?";
}

/* ---- Thread health --------------------------------------------------------- */
void health_report_job(int task, long response_ns, int missed)
{
    pthread_mutex_lock(&health_mutex[task]);
    task_health_t *h = &health[task];
    h->cycles++;
    h->misses      += missed ? 1 : 0;
    h->last_resp_ns = response_ns;
    if (response_ns > h->max_resp_ns)
        h->max_resp_ns = response_ns;
    pthread_mutex_unlock(&health_mutex[task]);
}

void health_report_skipped(int task, long periods)
{
    pthread_mutex_lock(&health_mutex[task]);
    health[task].skipped += periods;
    pthread_mutex_unlock(&health_mutex[task]);
}

void health_report_wait(int task, long wait_ns)
{
    pthread_mutex_lock(&health_mutex[task]);
    if (wait_ns > health[task].max_wait_ns)
        health[task].max_wait_ns = wait_ns;
    pthread_mutex_unlock(&health_mutex[task]);
}

void health_report_latency(int task, long latency_ns)
{
    pthread_mutex_lock(&health_mutex[task]);
    if (latency_ns > health[task].max_latency_ns)
        health[task].max_latency_ns = latency_ns;
    pthread_mutex_unlock(&health_mutex[task]);
}

const char *task_name(int task)
{
    static const char *name[TASK_COUNT] = {
        [TASK_PHYSICS] = "physics",       [TASK_COORD] = "coordinator",
        [TASK_ESTIMATOR] = "estimator",   [TASK_SUPERVISOR] = "supervisor",
        [TASK_MONITOR] = "monitor",       [TASK_LOAD] = "cpu_load",
        [TASK_LEG0] = "leg0", "leg1", "leg2", "leg3", "leg4", "leg5",
    };
    return (task >= 0 && task < TASK_COUNT) ? name[task] : "?";
}

task_health_t health_get(int task)
{
    pthread_mutex_lock(&health_mutex[task]);
    task_health_t h = health[task];
    pthread_mutex_unlock(&health_mutex[task]);
    return h;
}
