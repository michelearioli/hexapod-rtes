/*
 * gait.h - Gait coordinator and per-leg foot trajectory.
 *
 * Split on purpose into two parts that become separate threads in phase 4:
 *   gait_step()   coordinator: ramps the command, advances the global phase
 *   leg_update()  one leg: foot trajectory from the phase, then IK
 * leg_update() reads the gait state but never writes it.
 */
#ifndef GAIT_H
#define GAIT_H

#include "common.h"
#include "kinematics.h"

/* Desired body velocity, body frame. */
typedef struct {
    double vx;   /* forward (m/s) */
    double vy;   /* left (m/s) */
    double wz;   /* yaw rate, counter-clockwise (rad/s) */
} body_cmd_t;

/* Gait patterns. Only the tripod is used; other gaits are possible extensions. */
typedef enum {
    GAIT_TRIPOD = 0,
    GAIT_COUNT
} gait_type_t;

typedef struct {
    gait_type_t type;
    double      phase;     /* global phase in [0, 1) */
    int         walking;   /* 0: standing still, phase frozen */
    body_cmd_t  cmd;       /* ramped command actually used by the legs */
    double      height;    /* hip above the feet: STAND_HEIGHT..SIT_HEIGHT */
} gait_state_t;

/* Standing still, tripod, zero command. */
void gait_init(gait_state_t *g);

/* Coordinator tick: ramp the command towards target and advance the phase
 * by dt. Starts walking on a non-zero command; on a zero command it stops
 * at the next half cycle, where every foot is on the ground. */
void gait_step(gait_state_t *g, body_cmd_t target, double dt);

/* Coordinator tick: move the body height towards target (SIT_HEIGHT or
 * STAND_HEIGHT) at HEIGHT_RATE. Only while standing still, with all six
 * feet on the ground: a walking robot first stops, then sits. */
void gait_set_height(gait_state_t *g, double target, double dt);

/* Foot target of one leg (leg frame) for the current gait state. */
vec3_t leg_foot_target(int leg, const gait_state_t *g);

/* Leg tick: foot target + IK. Returns a KIN_* code; on error q is left
 * unchanged and the servo keeps the last valid angles. */
int leg_update(int leg, const gait_state_t *g, double q[JOINTS_PER_LEG]);

#endif /* GAIT_H */
