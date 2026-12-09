/* rt_utils.h - RT thread creation (policy, priority, core) and periodic
 * release with deadline check. */
#ifndef RT_UTILS_H
#define RT_UTILS_H

#include <pthread.h>
#include <time.h>

/* Falls back to SCHED_OTHER (with a warning) without rtprio permission. */
int rt_thread_create(pthread_t *thread, const char *name,
                     void *(*fn)(void *), void *arg, int prio, int cpu);

const char *rt_policy_name(void);

/* -1 if the caller is not SCHED_FIFO. */
int rt_set_my_priority(int prio);

/* Thread CPU time, not wall time: if preempted, the work still costs ns of CPU. */
void rt_busy_cpu(long ns);

typedef struct {
    struct timespec release;   /* absolute release of the current job */
    long            period_ns;
    int             task;      /* TASK_* */
} rt_period_t;

/* First release = the common start time: synchronous release. */
void rt_period_start(rt_period_t *p, long period_ns, int task);
/* Implicit deadline = period. */
void rt_period_job_done(rt_period_t *p);
void rt_period_wait(rt_period_t *p);

void timespec_add_ns(struct timespec *t, long ns);
long timespec_diff_ns(const struct timespec *a, const struct timespec *b); /* a-b */

#endif /* RT_UTILS_H */
