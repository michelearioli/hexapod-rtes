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
 * Up to phase 5b: the battery.
 *   battery < 30 %  -> DEGRADED (half speed)
 *   battery < 10 %  -> EMERGENCY: stop, sit down; when the measured leg
 *                      height says it is down -> SEATED, servos off.
 */
#include "supervisor.h"

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

/* Which causes lead to which mode. */
#define EMERGENCY_CAUSES (CAUSE_BATTERY_CRITICAL)
#define DEGRADED_CAUSES  (CAUSE_BATTERY_LOW)

/* Measurements -> causes. battery_valid = 0 right after a reset, until
 * the monitor has published the recharged level. */
static unsigned detect(double battery, int battery_valid)
{
    unsigned causes = 0;
    if (!battery_valid)
        return causes;
    if (battery < BATTERY_LOW)
        causes |= CAUSE_BATTERY_LOW;
    if (battery < BATTERY_CRITICAL)
        causes |= CAUSE_BATTERY_CRITICAL;
    return causes;
}

/* (mode, causes, seated) -> next mode. Pure function: easy to reason
 * about and to test.
 *  - DEGRADED is left as soon as its cause disappears;
 *  - EMERGENCY is not: once sitting down started, it goes on to SEATED;
 *  - SEATED is left only with a reset (handled by the caller).
 * `seated` is measured, not assumed: the legs really are down. */
static sys_mode_t next_mode(sys_mode_t mode, unsigned causes, int seated)
{
    switch (mode) {
    case MODE_SEATED:
        return MODE_SEATED;
    case MODE_EMERGENCY:
        return seated ? MODE_SEATED : MODE_EMERGENCY;
    default:
        if (causes & EMERGENCY_CAUSES) return MODE_EMERGENCY;
        if (causes & DEGRADED_CAUSES)  return MODE_DEGRADED;
        return MODE_NORMAL;
    }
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
    system_state_t sys = { MODE_NORMAL, 0, 1.0, 0, 0 };  /* owned here */
    rt_period_t period;

    start_barrier_wait();
    rt_period_start(&period, NSEC_PER_SEC / SUPERVISOR_HZ, TASK_SUPERVISOR);

    while (shared_running()) {
        /* 1. Inputs. */
        if (reset_take(RESET_SUPERVISOR))
            sys.mode = MODE_NORMAL;
        /* Read the flag BEFORE the level: if the monitor has already
         * acknowledged the reset, the level read afterwards is the new one.
         * Otherwise right after R the old empty battery would bring the
         * robot straight back to EMERGENCY. */
        int battery_valid = !reset_pending(RESET_BATTERY);
        double battery    = battery_get();
        robot_state_t rs;
        robot_state_read(&rs);

        /* 2-3. Detect and decide. */
        int seated      = rs.leg_height < SIT_HEIGHT + SEATED_TOL;
        sys.causes      = detect(battery, battery_valid);
        sys.mode        = next_mode(sys.mode, sys.causes, seated);

        /* Commands for the other threads. Servos off only for an empty
         * battery, and only once seated: switching them off while
         * standing would drop the robot. */
        sys.speed_scale = speed_scale(sys.mode);
        sys.sit         = sys.mode == MODE_EMERGENCY || sys.mode == MODE_SEATED;
        sys.servos_off  = sys.mode == MODE_SEATED &&
                          (sys.causes & CAUSE_BATTERY_CRITICAL);

        /* 4. Publish. */
        system_state_write(&sys);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
