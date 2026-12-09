/* cpu_load_thread.c - Burns 14 ms of CPU every 20 ms on core 0. With fault L it raises
 * itself to 78: above the gait controller, below physics and supervisor. */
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

    rt_period_start(&period, NSEC_PER_SEC / LOAD_HZ, TASK_LOAD);

    while (shared_running()) {
        /* Each thread changes only its own priority. */
        int want = faults_get().cpu_overload ? PRIO_LOAD_HIGH : PRIO_LOAD;
        if (want != prio) {
            if (rt_set_my_priority(want) != 0)
                fprintf(stderr, "cpu_load: cannot change priority\n");
            prio = want;
        }

        rt_busy_cpu(LOAD_BUSY_NS);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
