/* gait.c - Leg phase = phase + offset: stance below duty (foot slides back),
 * swing above. */
#include "gait.h"

#include <math.h>

/* Tripod: legs 0,2,4 and 1,3,5 half a cycle apart, one triangle always down. */
static const double gait_offset[GAIT_COUNT][NUM_LEGS] = {
    [GAIT_TRIPOD] = { 0.0, 0.5, 0.0, 0.5, 0.0, 0.5 },
};

static const double gait_duty[GAIT_COUNT] = {
    [GAIT_TRIPOD] = 0.5,
};

static double clamp(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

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
    /* Ramp: a step in the command would make every foot jump. */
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

    if (!g->walking) {
        if (!moving)
            return;
        if (fabs(g->height - STAND_HEIGHT) > eps) {
            /* Still sitting or standing up: hold the ramp at 0 meanwhile. */
            g->cmd = (body_cmd_t){ 0.0, 0.0, 0.0 };
            return;
        }
        g->walking = 1;
    }

    double next = g->phase + dt / GAIT_PERIOD;
    if (!moving) {
        /* At a multiple of 0.5 all six feet are on the ground. */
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
    vec3_t home = leg_to_body(leg, (vec3_t){ STAND_REACH, 0.0, -g->height });

    /* Stride = body velocity at the foot (v + w x p) times stance time. */
    double duty     = gait_duty[g->type];
    double t_stance = duty * GAIT_PERIOD;
    double sx = (g->cmd.vx - g->cmd.wz * home.y) * t_stance;
    double sy = (g->cmd.vy + g->cmd.wz * home.x) * t_stance;

    double ph = fmod(g->phase + gait_offset[g->type][leg], 1.0);
    vec3_t p  = home;

    if (ph < duty) {
        double s = ph / duty;
        p.x += sx * (0.5 - s);
        p.y += sy * (0.5 - s);
    } else {
        /* Cosine profile: zero foot speed at lift-off and touch-down. */
        double u = (ph - duty) / (1.0 - duty);
        double k = 0.5 * (1.0 - cos(M_PI * u));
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
