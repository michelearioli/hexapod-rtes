/*
 * cpu_load_thread.c - A controlled CPU hog on the shared core.
 *
 * Every 20 ms it burns 14 ms of its own CPU time (70 % of core 0).
 *  - Normally at priority 40: every control thread is above it and
 *    preempts it, so it only slows down what is below (monitor, and the
 *    priority-inversion demo of phase 6).
 *  - Fault L: a "runaway high-priority task". At the start of its job it
 *    reads the flag and raises ITS OWN priority to 78: now it is above the
 *    coordinator (75) and the legs (70), which miss their deadlines, but
 *    still below the physics (80, other core anyway) and the supervisor
 *    (90), which keep running and can react. When the fault is cleared it
 *    goes back to 40 by itself.
 *
 * It works in bursts, not in an endless loop: even at 78 it leaves 6 ms
 * every 20 ms to the lower threads, so the core is never frozen.
 */
#include "cpu_load_thread.h"

#include <stdio.h>

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

void *cpu_load_thread(void *arg)
{
    (void)arg;
    int prio = PRIO_LOAD;
    rt_period_t period;

    start_barrier_wait();
    rt_period_start(&period, NSEC_PER_SEC / LOAD_HZ, TASK_LOAD);

    while (shared_running()) {
        /* 1. Apply the fault to itself, only on a change. */
        int want = faults_get().cpu_overload ? PRIO_LOAD_HIGH : PRIO_LOAD;
        if (want != prio) {
            if (rt_set_my_priority(want) != 0)
                fprintf(stderr, "cpu_load: cannot change priority\n");
            prio = want;
        }

        /* 2. The load itself. */
        rt_busy_cpu(LOAD_BUSY_NS);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
