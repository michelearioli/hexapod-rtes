/*
 * rt_utils.h - Real-time helpers: thread creation with a SCHED_FIFO
 * priority and a CPU core, periodic activation with absolute time,
 * response-time and deadline measurement.
 *
 * A periodic thread looks like this:
 *
 *     rt_period_t p;
 *     rt_period_start(&p, period_ns, TASK_X);
 *     while (shared_running()) {
 *         ... job ...
 *         rt_period_job_done(&p);   // response time, deadline check
 *         rt_period_wait(&p);       // sleep until the next release
 *     }
 */
#ifndef RT_UTILS_H
#define RT_UTILS_H

#include <pthread.h>
#include <time.h>

/* Create a thread named `name` (visible in htop/ps) with priority `prio`
 * on core `cpu`. With USE_SCHED_FIFO = 0, or without permission to use
 * SCHED_FIFO, it falls back to SCHED_OTHER and says so once.
 * Returns 0 on success, an errno code otherwise. */
int rt_thread_create(pthread_t *thread, const char *name,
                     void *(*fn)(void *), void *arg, int prio, int cpu);

/* "SCHED_FIFO" or "SCHED_OTHER": what the threads actually got. */
const char *rt_policy_name(void);

/* Keep every CPU out of deep idle states (C-states) until
 * rt_release_cpus(). An idle core that sleeps deeply needs hundreds of
 * microseconds to wake up: release latency that would add to every
 * response time. Uses the kernel PM QoS interface /dev/cpu_dma_latency
 * (the request holds while the file stays open), like cyclictest.
 * Returns 0, or -1 with a warning if the file cannot be written. */
int  rt_keep_cpus_awake(void);
void rt_release_cpus(void);

/* Change the priority of the calling thread (each thread manages only
 * itself). Does nothing and returns -1 if it is not SCHED_FIFO. */
int rt_set_my_priority(int prio);

/* Busy-wait until the calling thread has used `ns` of CPU time.
 * CLOCK_THREAD_CPUTIME_ID, not wall time: if the thread is preempted the
 * clock stops, so the work really costs `ns` of this thread's CPU. */
void rt_busy_cpu(long ns);

/* Periodic activation of one task. */
typedef struct {
    struct timespec release;   /* absolute release time of the current job */
    long            period_ns;
    int             task;      /* TASK_* id used to report health */
} rt_period_t;

/* First release = the common start time (start_time_get()): sleeps
 * until then. All periodic threads release together at that instant. */
void rt_period_start(rt_period_t *p, long period_ns, int task);

/* End of the job: response time = now - release. The deadline is
 * implicit (= period): the job misses it if it ends after the next
 * release. The result goes to the task health in shared_state. */
void rt_period_job_done(rt_period_t *p);

/* Sleep until the next release (absolute time: no drift). If the next
 * release is already in the past, the missed periods are skipped instead
 * of running a burst of back-to-back jobs. On wake-up it records the
 * release latency (now - release). */
void rt_period_wait(rt_period_t *p);

/* Same measurement for jobs not released by a timer (the legs are
 * released by barrier A): response = now - release, missed if it is
 * longer than deadline_ns. */
void rt_report_job(int task, const struct timespec *release, long deadline_ns);

/* timespec arithmetic */
void timespec_add_ns(struct timespec *t, long ns);
long timespec_diff_ns(const struct timespec *a, const struct timespec *b); /* a-b */

#endif /* RT_UTILS_H */
