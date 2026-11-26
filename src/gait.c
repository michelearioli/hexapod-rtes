/*
 * gait.c - Gait tables, command ramp, phase and foot trajectory.
 *
 * Each leg has its own phase phi_i = (phase + offset_i) mod 1:
 *   phi_i <  duty  -> stance: foot on the ground, slides backward
 *   phi_i >= duty  -> swing:  foot lifted, returns forward
 * The trajectory is a pure function of (phase, command): legs keep no
 * memory, so in phase 4 every leg thread computes its own foot alone.
 */
#include "gait.h"

#include <math.h>

/* Phase offset of every leg, per gait. Tripod: legs 0,2,4 together and
 * 1,3,5 half a cycle later -> always one triangle of feet on the ground. */
static const double gait_offset[GAIT_COUNT][NUM_LEGS] = {
    [GAIT_TRIPOD] = { 0.0, 0.5, 0.0, 0.5, 0.0, 0.5 },
};

/* Duty factor: fraction of the cycle each foot spends on the ground. */
static const double gait_duty[GAIT_COUNT] = {
    [GAIT_TRIPOD] = 0.5,
};

static double clamp(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Move cur towards target by at most max_delta. */
static double approach(double cur, double target, double max_delta)
{
    return cur + clamp(target - cur, -max_delta, max_delta);
}

void gait_init(gait_state_t *g)
{
    g->type    = GAIT_TRIPOD;
    g->phase   = 0.0;
    g->walking = 0;
    g->cmd     = (body_cmd_t){ 0.0, 0.0, 0.0 };
    g->height  = STAND_HEIGHT;
}

void gait_step(gait_state_t *g, body_cmd_t target, double dt)
{
    /* 1. Saturate the request, then ramp: a step change of the command
     *    would make every foot jump (the trajectory depends on it). */
    target.vx = clamp(target.vx, -VX_MAX, VX_MAX);
    target.vy = clamp(target.vy, -VY_MAX, VY_MAX);
    target.wz = clamp(target.wz, -WZ_MAX, WZ_MAX);
    g->cmd.vx = approach(g->cmd.vx, target.vx, ACC_LIN_MAX * dt);
    g->cmd.vy = approach(g->cmd.vy, target.vy, ACC_LIN_MAX * dt);
    g->cmd.wz = approach(g->cmd.wz, target.wz, ACC_ANG_MAX * dt);

    const double eps = 1e-6;
    int moving = fabs(target.vx) > eps || fabs(target.vy) > eps ||
                 fabs(target.wz) > eps || fabs(g->cmd.vx) > eps ||
                 fabs(g->cmd.vy) > eps || fabs(g->cmd.wz) > eps;

    /* 2. Start / stop. */
    if (!g->walking) {
        if (!moving)
            return;                 /* standing still: phase frozen */
        if (fabs(g->height - STAND_HEIGHT) > eps) {
            /* Sitting or standing up: wait. The ramp must not grow
             * meanwhile, or the first step would start at full speed. */
            g->cmd = (body_cmd_t){ 0.0, 0.0, 0.0 };
            return;
        }
        g->walking = 1;
    }

    double next = g->phase + dt / GAIT_PERIOD;
    if (!moving) {
        /* Stop at the next multiple of 0.5: in the tripod one group has
         * just touched down and the other is about to lift off, so all
         * six feet are on the ground, at their neutral point (cmd = 0). */
        double boundary = (floor(g->phase * 2.0) + 1.0) / 2.0;
        if (next >= boundary) {
            g->phase   = fmod(boundary, 1.0);
            g->walking = 0;
            return;
        }
    }
    g->phase = fmod(next, 1.0);
}

void gait_set_height(gait_state_t *g, double target, double dt)
{
    if (!g->walking)
        g->height = approach(g->height, target, HEIGHT_RATE * dt);
}

vec3_t leg_foot_target(int leg, const gait_state_t *g)
{
    /* Neutral foot position, body frame. */
    vec3_t home = leg_to_body(leg, (vec3_t){ STAND_REACH, 0.0, -g->height });

    /* Stride = how far the body moves over this foot during one stance:
     * body velocity at the foot (v + w x p) times stance duration.
     * w x p = (-wz * p.y, wz * p.x): rotation is approximated by a chord. */
    double duty     = gait_duty[g->type];
    double t_stance = duty * GAIT_PERIOD;
    double sx = (g->cmd.vx - g->cmd.wz * home.y) * t_stance;
    double sy = (g->cmd.vy + g->cmd.wz * home.x) * t_stance;

    double ph = fmod(g->phase + gait_offset[g->type][leg], 1.0);
    vec3_t p  = home;

    if (ph < duty) {
        /* Stance: foot fixed on the ground = moves backward in the body
         * frame, from +stride/2 to -stride/2, at constant speed. */
        double s = ph / duty;                       /* 0..1 */
        p.x += sx * (0.5 - s);
        p.y += sy * (0.5 - s);
    } else {
        /* Swing: back to +stride/2 with a smooth (cosine) horizontal
         * profile, zero speed at lift-off and touch-down, and a sine
         * vertical profile of height STEP_HEIGHT. */
        double u = (ph - duty) / (1.0 - duty);      /* 0..1 */
        double k = 0.5 * (1.0 - cos(M_PI * u));     /* 0..1, smooth */
        p.x += sx * (k - 0.5);
        p.y += sy * (k - 0.5);
        p.z += STEP_HEIGHT * sin(M_PI * u);
    }
    return body_to_leg(leg, p);
}

int leg_update(int leg, const gait_state_t *g, double q[JOINTS_PER_LEG])
{
    return leg_ik(leg_foot_target(leg, g), q);
}
