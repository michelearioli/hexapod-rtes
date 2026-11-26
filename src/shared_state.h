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

#include "gait.h"

/* Initialize every lock. Call once in main, before creating threads. */
void shared_init(void);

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

/* ---- Reset request: main -> physics (atomic, no lock) ------------------
 * Only the physics thread writes mjData, so main asks and physics does. */
void reset_request(void);
int  reset_take(void);      /* 1 once per request, then 0 */

/* ---- Thread health: each periodic thread -> supervisor/overlay ---------
 * One mutex per task: tasks never contend with each other. */
enum {
    TASK_PHYSICS = 0,
    TASK_COUNT
};

typedef struct {
    long cycles;          /* jobs completed */
    long misses;          /* jobs that ended after their deadline */
    long skipped;         /* periods skipped after an overrun */
    long last_resp_ns;    /* response time of the last job */
    long max_resp_ns;     /* worst response time since start */
} task_health_t;

void          health_report_job(int task, long response_ns, int missed);
void          health_report_skipped(int task, long periods);
task_health_t health_get(int task);

#endif /* SHARED_STATE_H */
