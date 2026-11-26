/*
 * supervisor.c - Detects faults from measurements and decides the system
 * mode. It never reads the injected-fault flags: what it knows comes from
 * the battery level, the robot state and the thread health, as on a real
 * robot where nobody tells you that something broke.
 *
 * Each cycle:
 *   1. read the inputs (one lock at a time, copies);
 *   2. detect: measurements -> CAUSE_* bits;
 *   3. decide: (current mode, causes) -> next mode;
 *   4. publish the system state (rwlock) for the other threads.
 *
 * State machine (complete in the next steps):
 *
 *   NORMAL <--> DEGRADED --> EMERGENCY --> SEATED --(reset)--> NORMAL
 *
 * Phase 5a: only the battery, NORMAL <-> DEGRADED.
 */
#include "supervisor.h"

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

/* Measurements -> causes. */
static unsigned detect(double battery)
{
    unsigned causes = 0;
    if (battery < BATTERY_LOW)
        causes |= CAUSE_BATTERY_LOW;
    return causes;
}

/* (mode, causes) -> next mode. Pure function: easy to reason about and to
 * test. DEGRADED is left as soon as its cause disappears. */
static sys_mode_t next_mode(sys_mode_t mode, unsigned causes)
{
    if (mode == MODE_SEATED)
        return MODE_SEATED;               /* only a reset leaves it */
    if (causes & CAUSE_BATTERY_LOW)
        return MODE_DEGRADED;
    return MODE_NORMAL;
}

static double speed_scale(sys_mode_t mode)
{
    switch (mode) {
    case MODE_NORMAL:   return 1.0;
    case MODE_DEGRADED: return SPEED_SCALE_DEGRADED;
    default:            return 0.0;       /* EMERGENCY, SEATED: no walking */
    }
}

void *supervisor_thread(void *arg)
{
    (void)arg;
    system_state_t sys = { MODE_NORMAL, 0, 1.0 };   /* owned by this thread */
    rt_period_t period;

    start_barrier_wait();
    rt_period_start(&period, NSEC_PER_SEC / SUPERVISOR_HZ, TASK_SUPERVISOR);

    while (shared_running()) {
        /* 1. Inputs. */
        if (reset_take(RESET_SUPERVISOR))
            sys.mode = MODE_NORMAL;
        double battery = battery_get();

        /* 2-3. Detect and decide. */
        sys.causes      = detect(battery);
        sys.mode        = next_mode(sys.mode, sys.causes);
        sys.speed_scale = speed_scale(sys.mode);

        /* 4. Publish. */
        system_state_write(&sys);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
