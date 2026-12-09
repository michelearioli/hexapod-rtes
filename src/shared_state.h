/* shared_state.h - Every shared resource, one writer each. No thread ever
 * holds two locks at once, so deadlock is impossible. */
#ifndef SHARED_STATE_H
#define SHARED_STATE_H

#include <time.h>

#include "gait.h"

void shared_init(void);

/* Set by main before creating the threads (pthread_create orders memory). */
void            start_time_set(long delay_ns);
struct timespec start_time_get(void);

int  shared_running(void);
void shared_stop(void);

/* mjData. PRIO_INHERIT: main (SCHED_OTHER) holds it too, while physics waits. */
void sim_lock(void);
void sim_unlock(void);

/* Operator input (main -> threads). The supervisor never reads the faults:
 * it must discover them from the sensors. */
typedef struct {
    int battery_fast;      /* B, applied by the monitor */
    int cpu_overload;      /* L, applied by the load thread */
    unsigned broken_legs;  /* 1-6, applied by the physics */
} faults_t;

void       cmd_set(body_cmd_t cmd);
body_cmd_t cmd_get(void);
void       faults_set(const faults_t *f);
faults_t   faults_get(void);

/* Reset (key R): one flag per owner, each thread resets only its own data. */
enum { RESET_PHYSICS = 0, RESET_GAIT, RESET_SUPERVISOR, RESET_BATTERY,
       RESET_COUNT };
void reset_request(void);
int  reset_take(int who);
int  reset_pending(int who);

/* Battery 0..1: the priority-inversion resource, held hold_ns by the monitor. */
void   battery_set(double level, long hold_ns);
double battery_get(void);

/* System state (supervisor -> everyone). */
typedef enum {
    MODE_NORMAL = 0,
    MODE_DEGRADED,
    MODE_EMERGENCY,
    MODE_SEATED
} sys_mode_t;

enum {
    CAUSE_BATTERY_LOW      = 1u << 0,
    CAUSE_BATTERY_CRITICAL = 1u << 1,
    CAUSE_OVERLOAD         = 1u << 2,
    CAUSE_LEG_BROKEN       = 1u << 3
};

/* Commands, not only the mode: consumers need not know the state machine. */
typedef struct {
    sys_mode_t mode;
    unsigned   causes;         /* CAUSE_* bits */
    double     speed_scale;
    int        sit;
    int        servos_off;
    unsigned   broken_legs;    /* detected, bit i = leg i */
} system_state_t;

void system_state_write(const system_state_t *s);
void system_state_read(system_state_t *s);
const char *sys_mode_name(sys_mode_t mode);

/* Joint targets (gait -> physics, supervisor): copied whole, never half a cycle. */
void joint_targets_set(const double q[NUM_JOINTS]);
void joint_targets_get(double q[NUM_JOINTS]);

/* Robot state (estimator -> supervisor, monitor). */
typedef struct {
    double q[NUM_JOINTS];              /* measured (rad) */
    double torque[NUM_JOINTS];         /* Nm */
    double leg_height[NUM_LEGS];       /* hip above foot, FK of measured q */
} robot_state_t;

void robot_state_write(const robot_state_t *s);
void robot_state_read(robot_state_t *s);

/* Skips broken legs: they hang anywhere and say nothing about the body. */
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

/* Task statistics: atomics, one writer per row. A lock shared across cores
 * could make the physics wait for a preempted low-priority thread. */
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
    long jobs;
    long misses;
    long max_resp_ns;
    long sum_resp_ns;
} task_health_t;

void          health_report_job(int task, long response_ns, int missed);
task_health_t health_get(int task);
const char   *task_name(int task);

#endif /* SHARED_STATE_H */
