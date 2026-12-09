/* supervisor.c - Detects faults from measurements only, never from the fault flags,
 * and runs the mode state machine (see README). 50 Hz, priority 90. */
#include "supervisor.h"

#include <math.h>

#include "common.h"
#include "rt_utils.h"
#include "shared_state.h"

#define EMERGENCY_CAUSES (CAUSE_BATTERY_CRITICAL | CAUSE_LEG_BROKEN)
#define DEGRADED_CAUSES  (CAUSE_BATTERY_LOW | CAUSE_OVERLOAD)

/* Broken leg: target vs measured angle off for LEG_ERR_CYCLES in a row. Latched. */
typedef struct {
    int      over[NUM_LEGS];
    unsigned broken;
    int      grace;
} leg_detector_t;

static void legs_reset(leg_detector_t *ld)
{
    *ld = (leg_detector_t){ { 0 }, 0, (int)(LEG_GRACE * SUPERVISOR_HZ) };
}

static unsigned detect_broken_legs(leg_detector_t *ld, const robot_state_t *rs,
                                   int servos_off)
{
    if (servos_off)
        return ld->broken;
    if (ld->grace > 0) {
        ld->grace--;
        return ld->broken;
    }
    double want[NUM_JOINTS];
    joint_targets_get(want);
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        double err = 0.0;
        for (int j = JOINTS_PER_LEG * leg; j < JOINTS_PER_LEG * (leg + 1); j++)
            err = fmax(err, fabs(want[j] - rs->q[j]));
        ld->over[leg] = err > LEG_ERR_MAX ? ld->over[leg] + 1 : 0;
        if (ld->over[leg] >= LEG_ERR_CYCLES)
            ld->broken |= 1u << leg;
    }
    return ld->broken;
}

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

/* Once sitting down started it goes on to SEATED; only a reset leaves SEATED. */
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

/* Overload: new gait misses in OVERLOAD_CYCLES cycles in a row; one late job is noise. */
typedef struct {
    long last;
    int  bad_cycles;
    int  ok_cycles;
    int  active;
} overload_detector_t;

static long control_misses(void)
{
    return health_get(TASK_GAIT).misses;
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

static double speed_scale(sys_mode_t mode, unsigned causes)
{
    if (mode == MODE_EMERGENCY || mode == MODE_SEATED)
        return 0.0;
    if (causes & CAUSE_OVERLOAD)
        return 0.0;
    if (causes & CAUSE_BATTERY_LOW)
        return SPEED_SCALE_DEGRADED;
    return 1.0;
}

void *supervisor_thread(void *arg)
{
    (void)arg;
    system_state_t sys = { MODE_NORMAL, 0, 1.0, 0, 0, 0 };
    leg_detector_t legs;
    legs_reset(&legs);
    overload_detector_t overload;
    rt_period_t period;

    overload_reset(&overload);
    rt_period_start(&period, NSEC_PER_SEC / SUPERVISOR_HZ, TASK_SUPERVISOR);

    while (shared_running()) {
        if (reset_take(RESET_SUPERVISOR)) {
            sys.mode = MODE_NORMAL;
            overload_reset(&overload);
            legs_reset(&legs);
        }
        /* Flag before level: after R the old empty level must be ignored. */
        int battery_valid = !reset_pending(RESET_BATTERY);
        /* Blocks while the monitor holds the mutex: the priority inversion. */
        double battery    = battery_get();
        robot_state_t rs;
        robot_state_read(&rs);

        sys.broken_legs = detect_broken_legs(&legs, &rs, sys.servos_off);
        int seated      = robot_leg_height(&rs, sys.broken_legs) <
                          SIT_HEIGHT + SEATED_TOL;
        sys.causes      = detect(battery, battery_valid);
        if (sys.broken_legs)
            sys.causes |= CAUSE_LEG_BROKEN;
        if (detect_overload(&overload))
            sys.causes |= CAUSE_OVERLOAD;
        sys.mode        = next_mode(sys.mode, sys.causes, seated);

        /* Servos off only once seated: standing, the robot would drop. */
        sys.speed_scale = speed_scale(sys.mode, sys.causes);
        sys.sit         = sys.mode == MODE_EMERGENCY || sys.mode == MODE_SEATED;
        sys.servos_off  = sys.mode == MODE_SEATED &&
                          (sys.causes & CAUSE_BATTERY_CRITICAL);

        system_state_write(&sys);

        rt_period_job_done(&period);
        rt_period_wait(&period);
    }
    return NULL;
}
