/*
 * rt_utils.c - Real-time thread creation, periodic activation, deadlines.
 */
#include "rt_utils.h"

#include <errno.h>
#include <fcntl.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "common.h"
#include "shared_state.h"

/* Set once by rt_thread_create(); read by the overlay. Written only by the
 * main thread before/while it creates threads, never by the threads. */
static const char *policy_name = USE_SCHED_FIFO ? "SCHED_FIFO" : "SCHED_OTHER";

const char *rt_policy_name(void)
{
    return policy_name;
}

int rt_set_my_priority(int prio)
{
    int policy;
    struct sched_param sp;
    pthread_getschedparam(pthread_self(), &policy, &sp);
    if (policy != SCHED_FIFO)
        return -1;
    sp.sched_priority = prio;
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
}

void rt_busy_cpu(long ns)
{
    struct timespec start, now;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &start);
    do
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &now);
    while (timespec_diff_ns(&now, &start) < ns);
}

/* PM QoS request: valid while this file descriptor stays open. */
static int cpu_latency_fd = -1;

int rt_keep_cpus_awake(void)
{
    int fd = open("/dev/cpu_dma_latency", O_WRONLY);
    if (fd < 0) {
        perror("WARNING: /dev/cpu_dma_latency (see README)");
        return -1;
    }
    int32_t max_latency_us = 0;       /* 0: no deep idle state at all */
    if (write(fd, &max_latency_us, sizeof(max_latency_us)) !=
        (ssize_t)sizeof(max_latency_us)) {
        perror("WARNING: /dev/cpu_dma_latency write");
        close(fd);
        return -1;
    }
    cpu_latency_fd = fd;
    return 0;
}

void rt_release_cpus(void)
{
    if (cpu_latency_fd >= 0)
        close(cpu_latency_fd);        /* idle states allowed again */
    cpu_latency_fd = -1;
}

/* Thread attributes: CPU core always, SCHED_FIFO priority if requested. */
static void make_attr(pthread_attr_t *attr, int fifo, int prio, int cpu)
{
    pthread_attr_init(attr);

    /* Small stack: the default is 8 MB, and with mlockall the whole stack
     * is allocated and locked at creation. Our threads need very little
     * (MuJoCo uses its own memory arena inside mjData). */
    pthread_attr_setstacksize(attr, RT_STACK_SIZE);

    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    pthread_attr_setaffinity_np(attr, sizeof(set), &set);

    if (fifo) {
        struct sched_param sp = { .sched_priority = prio };
        /* Without EXPLICIT_SCHED the new thread inherits the creator's
         * policy (SCHED_OTHER) and the two lines below are ignored. */
        pthread_attr_setinheritsched(attr, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(attr, SCHED_FIFO);
        pthread_attr_setschedparam(attr, &sp);
    }
}

int rt_thread_create(pthread_t *thread, const char *name,
                     void *(*fn)(void *), void *arg, int prio, int cpu)
{
    pthread_attr_t attr;
    int fifo = USE_SCHED_FIFO && strcmp(policy_name, "SCHED_FIFO") == 0;

    make_attr(&attr, fifo, prio, cpu);
    int rc = pthread_create(thread, &attr, fn, arg);
    pthread_attr_destroy(&attr);

    if (rc == EPERM && fifo) {
        /* No permission for real-time scheduling (rtprio limit is 0):
         * keep working with the normal scheduler, but say it clearly. */
        fprintf(stderr, "WARNING: no permission for SCHED_FIFO, using "
                        "SCHED_OTHER (see the README to enable it)\n");
        policy_name = "SCHED_OTHER";
        make_attr(&attr, 0, prio, cpu);
        rc = pthread_create(thread, &attr, fn, arg);
        pthread_attr_destroy(&attr);
    }
    if (rc != 0) {
        fprintf(stderr, "pthread_create(%s): %s\n", name, strerror(rc));
        return rc;
    }
    pthread_setname_np(*thread, name);   /* max 15 characters */
    return 0;
}

/* ---- timespec arithmetic --------------------------------------------- */

void timespec_add_ns(struct timespec *t, long ns)
{
    t->tv_sec  += ns / NSEC_PER_SEC;
    t->tv_nsec += ns % NSEC_PER_SEC;
    if (t->tv_nsec >= NSEC_PER_SEC) {     /* keep tv_nsec in [0, 1e9) */
        t->tv_nsec -= NSEC_PER_SEC;
        t->tv_sec++;
    }
}

long timespec_diff_ns(const struct timespec *a, const struct timespec *b)
{
    return (a->tv_sec - b->tv_sec) * NSEC_PER_SEC + (a->tv_nsec - b->tv_nsec);
}

/* ---- periodic activation ----------------------------------------------- */

void rt_period_start(rt_period_t *p, long period_ns, int task)
{
    p->release   = start_time_get();      /* same instant for everyone */
    p->period_ns = period_ns;
    p->task      = task;
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &p->release, NULL)
           == EINTR)
        ;
}

void rt_report_job(int task, const struct timespec *release, long deadline_ns)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long response = timespec_diff_ns(&now, release);
    health_report_job(task, response, response > deadline_ns);
}

void rt_period_job_done(rt_period_t *p)
{
    /* implicit deadline: deadline = period */
    rt_report_job(p->task, &p->release, p->period_ns);
}

void rt_period_wait(rt_period_t *p)
{
    struct timespec now;
    timespec_add_ns(&p->release, p->period_ns);
    clock_gettime(CLOCK_MONOTONIC, &now);

    /* Overrun: the next release is already in the past. Skip the missed
     * periods (aligned to the original grid) instead of running them
     * back-to-back, which would only make the next jobs late too. */
    long late = timespec_diff_ns(&now, &p->release);
    if (late > 0) {
        long skip = late / p->period_ns + 1;
        timespec_add_ns(&p->release, skip * p->period_ns);
        health_report_skipped(p->task, skip);
    }

    /* Absolute sleep: the period does not drift with the job duration.
     * Restart if a signal interrupts the sleep. */
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &p->release, NULL)
           == EINTR)
        ;

    /* Release latency: how late the thread actually starts after its
     * release (timer, CPU wake-up from idle, scheduler). Part of every
     * response time, but not caused by the job itself. */
    clock_gettime(CLOCK_MONOTONIC, &now);
    health_report_latency(p->task, timespec_diff_ns(&now, &p->release));
}
