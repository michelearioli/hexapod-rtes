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
 * State machine:
 *
 *   NORMAL <--> DEGRADED --> EMERGENCY --> SEATED --(reset)--> NORMAL
 *
 * Faults and reactions:
 *   battery < 30 %  -> DEGRADED (half speed)
 *   gyro spike      -> DEGRADED, stop on the spot; walk again after
 *                      CALM_TIME of calm gyro and level attitude
 *   control loop missing deadlines in a row -> DEGRADED, stop on the
 *                      spot; walk again after OVERLOAD_CLEAR without
 *                      misses
 *   battery < 10 %  -> EMERGENCY: stop, sit down; when the measured leg
 *                      height says it is down -> SEATED, servos off.
 *   broken leg      -> EMERGENCY: its leg thread stops commanding it, the
 *                      robot stops and sits on the other five -> SEATED
 *                      (servos stay on).
 */
#include "supervisor.h"

#include <math.h>

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

/* Which causes lead to which mode. */
#define EMERGENCY_CAUSES (CAUSE_BATTERY_CRITICAL | CAUSE_LEG_BROKEN)
#define DEGRADED_CAUSES  (CAUSE_BATTERY_LOW | CAUSE_PUSH | CAUSE_OVERLOAD)

/* Push detector, with memory: a spike switches it on; it switches off
 * only after CALM_TIME of calm in a row (gyro low AND body level).
 * Without this hysteresis the robot would restart between two
 * oscillations of the same push. */
typedef struct {
    int active;
    int calm_cycles;
} push_detector_t;

static int detect_push(push_detector_t *p, const robot_state_t *rs)
{
    const int calm_needed = (int)(CALM_TIME * SUPERVISOR_HZ);
    if (rs->gyro_peak > GYRO_SPIKE) {
        p->active      = 1;
        p->calm_cycles = 0;
    } else if (p->active) {
        int calm = rs->gyro_peak < GYRO_CALM &&
                   fabs(rs->roll) < ATT_CALM && fabs(rs->pitch) < ATT_CALM;
        p->calm_cycles = calm ? p->calm_cycles + 1 : 0;
        if (p->calm_cycles >= calm_needed)
            p->active = 0;
    }
    return p->active;
}

/* Broken-leg detector: compares, for each leg, the angles the leg thread
 * asked for (shared buffer, the same the physics reads) with the angles
 * the sensors measure. A leg is broken when its worst joint is off by
 * more than LEG_ERR_MAX for LEG_ERR_CYCLES cycles in a row. Latched: a
 * broken leg stays broken until a reset. */
typedef struct {
    int      over[NUM_LEGS];   /* consecutive cycles over the threshold */
    unsigned broken;           /* bit mask */
    int      grace;            /* cycles left without checking */
} leg_detector_t;

static void legs_reset(leg_detector_t *ld)
{
    *ld = (leg_detector_t){ { 0 }, 0, (int)(LEG_GRACE * SUPERVISOR_HZ) };
}

static unsigned detect_broken_legs(leg_detector_t *ld, const robot_state_t *rs,
                                   int servos_off)
{
    if (servos_off)                 /* no servo is tracking anything */
        return ld->broken;
    if (ld->grace > 0) {            /* servos still reaching their targets */
        ld->grace--;
        return ld->broken;
    }
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        double want[JOINTS_PER_LEG], err = 0.0;
        leg_angles_get(leg, want);                  /* one lock at a time */
        for (int j = 0; j < JOINTS_PER_LEG; j++)
            err = fmax(err, fabs(want[j] - rs->q[JOINTS_PER_LEG * leg + j]));
        ld->over[leg] = err > LEG_ERR_MAX ? ld->over[leg] + 1 : 0;
        if (ld->over[leg] >= LEG_ERR_CYCLES)
            ld->broken |= 1u << leg;
    }
    return ld->broken;
}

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

/* Overload detector, on the health of the control loop (coordinator and
 * legs). One late cycle is not a fault (a cache miss, an interrupt):
 * only OVERLOAD_CYCLES supervisor periods IN A ROW with new misses are.
 * It clears after OVERLOAD_CLEAR without any new miss. */
typedef struct {
    long last;          /* control misses counted at the previous cycle */
    int  bad_cycles;    /* consecutive cycles with new misses */
    int  ok_cycles;     /* consecutive cycles without */
    int  active;
} overload_detector_t;

/* Deadline problems of the control loop so far: missed jobs, and
 * periods the coordinator had to skip after an overrun. */
static long control_misses(void)
{
    task_health_t h = health_get(TASK_COORD);
    long n = h.misses + h.skipped;
    for (int leg = 0; leg < NUM_LEGS; leg++)
        n += health_get(TASK_LEG0 + leg).misses;   /* one lock at a time */
    return n;
}

static void overload_reset(overload_detector_t *o)
{
    *o = (overload_detector_t){ control_misses(), 0, 0, 0 };
}

static int detect_overload(overload_detector_t *o)
{
    const int clear_needed = (int)(OVERLOAD_CLEAR * SUPERVISOR_HZ);
    long now = control_misses();
    if (now > o->last) {
        o->bad_cycles++;
        o->ok_cycles = 0;
    } else {
        o->bad_cycles = 0;
        o->ok_cycles++;
    }
    o->last = now;
    if (o->bad_cycles >= OVERLOAD_CYCLES)
        o->active = 1;
    else if (o->active && o->ok_cycles >= clear_needed)
        o->active = 0;
    return o->active;
}

/* DEGRADED means different things depending on the cause: the most
 * restrictive one wins. */
static double speed_scale(sys_mode_t mode, unsigned causes)
{
    if (mode == MODE_EMERGENCY || mode == MODE_SEATED)
        return 0.0;                       /* no walking */
    if (causes & (CAUSE_PUSH | CAUSE_OVERLOAD))
        return 0.0;                       /* stop on the spot */
    if (causes & CAUSE_BATTERY_LOW)
        return SPEED_SCALE_DEGRADED;
    return 1.0;
}

void *supervisor_thread(void *arg)
{
    (void)arg;
    system_state_t sys = { MODE_NORMAL, 0, 1.0, 0, 0, 0 };  /* owned here */
    push_detector_t push = { 0, 0 };
    leg_detector_t legs;
    legs_reset(&legs);
    overload_detector_t overload;
    rt_period_t period;

    start_barrier_wait();
    overload_reset(&overload);
    rt_period_start(&period, NSEC_PER_SEC / SUPERVISOR_HZ, TASK_SUPERVISOR);

    while (shared_running()) {
        /* 1. Inputs. */
        if (reset_take(RESET_SUPERVISOR)) {
            sys.mode = MODE_NORMAL;
            push     = (push_detector_t){ 0, 0 };
            overload_reset(&overload);    /* old misses do not count */
            legs_reset(&legs);
        }
        /* Read the flag BEFORE the level: if the monitor has already
         * acknowledged the reset, the level read afterwards is the new one.
         * Otherwise right after R the old empty battery would bring the
         * robot straight back to EMERGENCY. */
        int battery_valid = !reset_pending(RESET_BATTERY);
        double battery    = battery_get();
        robot_state_t rs;
        robot_state_read(&rs);

        /* 2-3. Detect and decide. */
        sys.broken_legs = detect_broken_legs(&legs, &rs, sys.servos_off);
        int seated      = robot_leg_height(&rs, sys.broken_legs) <
                          SIT_HEIGHT + SEATED_TOL;
        sys.causes      = detect(battery, battery_valid);
        if (sys.broken_legs)
            sys.causes |= CAUSE_LEG_BROKEN;
        if (detect_push(&push, &rs))
            sys.causes |= CAUSE_PUSH;
        if (detect_overload(&overload))
            sys.causes |= CAUSE_OVERLOAD;
        sys.mode        = next_mode(sys.mode, sys.causes, seated);

        /* Commands for the other threads. Servos off only for an empty
         * battery, and only once seated: switching them off while
         * standing would drop the robot. */
        sys.speed_scale = speed_scale(sys.mode, sys.causes);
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
