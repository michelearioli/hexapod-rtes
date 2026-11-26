/*
 * test_gait.c - Unit tests for gait.c (no MuJoCo, no threads).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "common.h"
#include "gait.h"

static int failures = 0;

#define CHECK(cond, what)                                                     \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("FAIL %s (line %d)\n", what, __LINE__);                    \
            failures++;                                                       \
        }                                                                     \
    } while (0)

static gait_state_t state(double phase, double vx, double vy, double wz)
{
    gait_state_t g;
    gait_init(&g);
    g.phase   = phase;
    g.walking = 1;
    g.cmd     = (body_cmd_t){ vx, vy, wz };
    return g;
}

static int on_ground(vec3_t p) { return fabs(p.z + STAND_HEIGHT) < 1e-9; }

/* 1. Every foot target is reachable and inside the joint limits for all
 *    extreme commands and all phases (this is what fixes VX/VY/WZ_MAX). */
static void test_reachable(void)
{
    const double v[3] = { -1.0, 0.0, 1.0 };
    for (int a = 0; a < 3; a++)
        for (int b = 0; b < 3; b++)
            for (int c = 0; c < 3; c++)
                for (int k = 0; k < 200; k++) {
                    gait_state_t g = state(k / 200.0, v[a] * VX_MAX,
                                           v[b] * VY_MAX, v[c] * WZ_MAX);
                    for (int leg = 0; leg < NUM_LEGS; leg++) {
                        double q[3];
                        CHECK(leg_update(leg, &g, q) == KIN_OK,
                              "target inside joint limits");
                    }
                }
}

/* 2. Tripod: at every phase at least 3 feet are on the ground. */
static void test_support(void)
{
    for (int k = 0; k < 1000; k++) {
        gait_state_t g = state(k / 1000.0, VX_MAX, 0.0, 0.0);
        int n = 0;
        for (int leg = 0; leg < NUM_LEGS; leg++)
            n += on_ground(leg_to_body(leg, leg_foot_target(leg, &g)));
        CHECK(n >= 3, "at least 3 feet on the ground");
    }
}

/* 3. A stance foot moves backward exactly at the body speed: no slipping. */
static void test_stance_speed(void)
{
    const double vx = 0.1, vy = 0.05, dphase = 0.01;
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        gait_state_t g1 = state(0.1, vx, vy, 0.0);
        gait_state_t g2 = state(0.1 + dphase, vx, vy, 0.0);
        vec3_t p1 = leg_to_body(leg, leg_foot_target(leg, &g1));
        vec3_t p2 = leg_to_body(leg, leg_foot_target(leg, &g2));
        if (!on_ground(p1) || !on_ground(p2))
            continue;                               /* swinging leg */
        double dt = dphase * GAIT_PERIOD;
        CHECK(fabs((p2.x - p1.x) / dt + vx) < 1e-9, "stance speed x");
        CHECK(fabs((p2.y - p1.y) / dt + vy) < 1e-9, "stance speed y");
    }
}

/* 4. Start/stop: walking starts on a command; after the command returns
 *    to zero the gait stops on a half cycle with all feet on the ground. */
static void test_start_stop(void)
{
    gait_state_t g;
    gait_init(&g);
    const double dt = 1.0 / CONTROL_HZ;
    body_cmd_t go = { VX_MAX, 0.0, 0.0 }, halt = { 0.0, 0.0, 0.0 };

    gait_step(&g, halt, dt);
    CHECK(!g.walking && g.phase == 0.0, "still without a command");

    for (int i = 0; i < 300; i++)
        gait_step(&g, go, dt);
    CHECK(g.walking, "walking with a command");
    CHECK(fabs(g.cmd.vx - VX_MAX) < 1e-9, "ramp reached the target");

    for (int i = 0; i < 300 && g.walking; i++)
        gait_step(&g, halt, dt);
    CHECK(!g.walking, "stopped after the command went to zero");
    CHECK(fabs(fmod(g.phase * 2.0, 1.0)) < 1e-9, "stopped on a half cycle");
    for (int leg = 0; leg < NUM_LEGS; leg++)
        CHECK(on_ground(leg_to_body(leg, leg_foot_target(leg, &g))),
              "all feet down when stopped");
}

/* 5. Sit and stand up: every height between STAND and SIT is reachable,
 *    the gait does not start walking until it is standing again. */
static void test_sit(void)
{
    gait_state_t g;
    gait_init(&g);
    const double dt = 1.0 / CONTROL_HZ;
    double q[JOINTS_PER_LEG];

    for (int i = 0; i < 300; i++) {
        gait_set_height(&g, SIT_HEIGHT, dt);
        for (int leg = 0; leg < NUM_LEGS; leg++)
            CHECK(leg_update(leg, &g, q) == KIN_OK, "sitting pose reachable");
    }
    CHECK(fabs(g.height - SIT_HEIGHT) < 1e-9, "seated");

    body_cmd_t go = { VX_MAX, 0.0, 0.0 };
    gait_step(&g, go, dt);
    CHECK(!g.walking, "no walking while seated");

    for (int i = 0; i < 300; i++)
        gait_set_height(&g, STAND_HEIGHT, dt);
    gait_step(&g, go, dt);
    CHECK(g.walking, "walks again once standing");
}

int main(void)
{
    test_reachable();
    test_support();
    test_stance_speed();
    test_start_stop();
    test_sit();

    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return EXIT_FAILURE;
    }
    printf("All gait tests passed\n");
    return EXIT_SUCCESS;
}
