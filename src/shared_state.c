/*
 * shared_state.c - Shared resources and their protection.
 */
#include "shared_state.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>

/* ---- Flags: atomics -----------------------------------------------------
 * A plain int read in a loop by another thread may be cached in a
 * register by the compiler and never seen to change; it is also a data
 * race (undefined behaviour in C11). atomic_int fixes both, with no lock. */
static atomic_int running = 1;
static atomic_int reset_pending = 0;

int  shared_running(void) { return atomic_load(&running); }
void shared_stop(void)    { atomic_store(&running, 0); }

void reset_request(void)  { atomic_store(&reset_pending, 1); }
int  reset_take(void)     { return atomic_exchange(&reset_pending, 0); }

/* ---- Locks ------------------------------------------------------------- */
static pthread_mutex_t sim_mutex;
static pthread_mutex_t cmd_mutex;
static pthread_mutex_t health_mutex[TASK_COUNT];

static body_cmd_t    cmd;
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
    for (int i = 0; i < TASK_COUNT; i++)
        mutex_init(&health_mutex[i], 0);
}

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

task_health_t health_get(int task)
{
    pthread_mutex_lock(&health_mutex[task]);
    task_health_t h = health[task];
    pthread_mutex_unlock(&health_mutex[task]);
    return h;
}
