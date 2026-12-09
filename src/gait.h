/* gait.h - Tripod gait: command ramp and phase (once per cycle),
 * foot trajectory + IK (per leg). */
#ifndef GAIT_H
#define GAIT_H

#include "common.h"
#include "kinematics.h"

typedef struct {
    double vx;   /* forward (m/s) */
    double vy;   /* left (m/s) */
    double wz;   /* yaw rate, counter-clockwise (rad/s) */
} body_cmd_t;

typedef enum {
    GAIT_TRIPOD = 0,
    GAIT_COUNT
} gait_type_t;

typedef struct {
    gait_type_t type;
    double      phase;     /* [0, 1) */
    int         walking;
    body_cmd_t  cmd;       /* ramped command */
    double      height;    /* hip above the feet */
} gait_state_t;

void gait_init(gait_state_t *g);

/* On a zero command it stops at the next half cycle, with all six feet down. */
void gait_step(gait_state_t *g, body_cmd_t target, double dt);

/* Only while standing still: a walking robot first stops, then sits. */
void gait_set_height(gait_state_t *g, double target, double dt);

vec3_t leg_foot_target(int leg, const gait_state_t *g);

/* Returns a KIN_* code; on error q keeps the last valid angles. */
int leg_update(int leg, const gait_state_t *g, double q[JOINTS_PER_LEG]);

#endif /* GAIT_H */
