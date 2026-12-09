/* rt_utils.c - RT thread creation and periodic activation. */
#include "rt_utils.h"

#include <errno.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>

#include "common.h"
#include "shared_state.h"

/* Written only by main while creating the threads. */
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

static void make_attr(pthread_attr_t *attr, int fifo, int prio, int cpu)
{
    pthread_attr_init(attr);

    pthread_attr_setstacksize(attr, RT_STACK_SIZE);

    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    pthread_attr_setaffinity_np(attr, sizeof(set), &set);

    if (fifo) {
        struct sched_param sp = { .sched_priority = prio };
        /* Otherwise the thread inherits main's SCHED_OTHER. */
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
    pthread_setname_np(*thread, name);
    return 0;
}

void timespec_add_ns(struct timespec *t, long ns)
{
    t->tv_sec  += ns / NSEC_PER_SEC;
    t->tv_nsec += ns % NSEC_PER_SEC;
    if (t->tv_nsec >= NSEC_PER_SEC) {
        t->tv_nsec -= NSEC_PER_SEC;
        t->tv_sec++;
    }
}

long timespec_diff_ns(const struct timespec *a, const struct timespec *b)
{
    return (a->tv_sec - b->tv_sec) * NSEC_PER_SEC + (a->tv_nsec - b->tv_nsec);
}

void rt_period_start(rt_period_t *p, long period_ns, int task)
{
    p->release   = start_time_get();
    p->period_ns = period_ns;
    p->task      = task;
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &p->release, NULL)
           == EINTR)
        ;
}

void rt_period_job_done(rt_period_t *p)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long response = timespec_diff_ns(&now, &p->release);
    health_report_job(p->task, response, response > p->period_ns);
}

void rt_period_wait(rt_period_t *p)
{
    struct timespec now;
    timespec_add_ns(&p->release, p->period_ns);
    clock_gettime(CLOCK_MONOTONIC, &now);

    /* Overrun: skip the missed periods, back-to-back jobs would all be late. */
    long late = timespec_diff_ns(&now, &p->release);
    if (late > 0) {
        long skip = late / p->period_ns + 1;
        timespec_add_ns(&p->release, skip * p->period_ns);
    }

    /* Absolute time: no drift. */
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &p->release, NULL)
           == EINTR)
        ;
}
