/*
 * test_kinematics.c - Unit tests for kinematics.c (no MuJoCo, no threads).
 * Run with: ctest --test-dir build   or   ./build/test_kinematics
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "common.h"
#include "kinematics.h"

static int failures = 0;

#define CHECK_NEAR(a, b, tol, what)                                           \
    do {                                                                      \
        double a_ = (a), b_ = (b);                                            \
        if (!(fabs(a_ - b_) <= (tol))) {                                      \
            printf("FAIL %s: %.9f vs %.9f (line %d)\n", what, a_, b_,         \
                   __LINE__);                                                 \
            failures++;                                                       \
        }                                                                     \
    } while (0)

#define DEG(x) ((x) * 180.0 / M_PI)

/* 1. The worked example of the project document. */
static void test_reference_example(void)
{
    double q[3];
    int rc = leg_ik((vec3_t){ 0.15, 0.0, -0.10 }, q);
    CHECK_NEAR(rc, KIN_OK, 0, "example reachable");
    CHECK_NEAR(DEG(q[JOINT_COXA]),  0.0,   0.01, "example theta1");
    CHECK_NEAR(DEG(q[JOINT_FEMUR]), 12.97, 0.01, "example theta2");
    CHECK_NEAR(DEG(q[JOINT_TIBIA]), 92.39, 0.01, "example theta3");
}

/* 2. FK(IK(p)) == p on a grid covering the walking workspace. */
static void test_ik_then_fk(void)
{
    int n = 0;
    for (double x = 0.08; x <= 0.20; x += 0.01)
        for (double y = -0.06; y <= 0.06; y += 0.01)
            for (double z = -0.14; z <= -0.02; z += 0.01) {
                vec3_t p = { x, y, z }, back;
                double q[3];
                if (leg_ik(p, q) != KIN_OK)
                    continue;               /* outside workspace: skip */
                back = leg_fk(q);
                CHECK_NEAR(back.x, p.x, 1e-9, "ik->fk x");
                CHECK_NEAR(back.y, p.y, 1e-9, "ik->fk y");
                CHECK_NEAR(back.z, p.z, 1e-9, "ik->fk z");
                n++;
            }
    printf("ik->fk: %d reachable points checked\n", n);
}

/* 3. IK(FK(q)) == q for angles in the joint ranges with the knee bent
 *    (theta3 > 0: with a straight knee the solution is not unique). */
static void test_fk_then_ik(void)
{
    srand(42);                              /* reproducible */
    for (int i = 0; i < 10000; i++) {
        double q[3] = {
            -0.7 + 1.4 * rand() / RAND_MAX,  /* coxa  */
            -0.9 + 2.4 * rand() / RAND_MAX,  /* femur */
             0.1 + 2.4 * rand() / RAND_MAX,  /* tibia */
        };
        double q2[3];
        vec3_t p = leg_fk(q);
        /* Signed reach along the leg plane: if <= 0 the foot is above or
         * behind the coxa axis, where theta1 is undefined or flips by 180
         * deg. Physically meaningless for walking: skip. */
        if (p.x * cos(q[0]) + p.y * sin(q[0]) < 1e-3)
            continue;
        CHECK_NEAR(leg_ik(p, q2), KIN_OK, 0, "fk->ik reachable");
        for (int j = 0; j < 3; j++)
            CHECK_NEAR(q2[j], q[j], 1e-9, "fk->ik angle");
    }
}

/* 4. Body <-> leg transforms: inverse of each other, hip at the origin,
 *    and a point radially outside the hip lies on the leg x axis. */
static void test_frames(void)
{
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        double a = leg_mount_angle(leg);
        vec3_t hip = { BODY_RADIUS * cos(a), BODY_RADIUS * sin(a), 0.0 };
        vec3_t h = body_to_leg(leg, hip);
        CHECK_NEAR(h.x, 0.0, 1e-12, "hip -> origin x");
        CHECK_NEAR(h.y, 0.0, 1e-12, "hip -> origin y");

        vec3_t out = { 0.25 * cos(a), 0.25 * sin(a), -0.1 };
        vec3_t o = body_to_leg(leg, out);
        CHECK_NEAR(o.x, 0.15, 1e-12, "radial point x");
        CHECK_NEAR(o.y, 0.0,  1e-12, "radial point y");

        vec3_t p = { 0.123, -0.045, -0.067 };
        vec3_t back = leg_to_body(leg, body_to_leg(leg, p));
        CHECK_NEAR(back.x, p.x, 1e-12, "body->leg->body x");
        CHECK_NEAR(back.y, p.y, 1e-12, "body->leg->body y");
        CHECK_NEAR(back.z, p.z, 1e-12, "body->leg->body z");
    }
}

/* 5. Unreachable points are rejected and q is left untouched. */
static void test_unreachable(void)
{
    double q[3] = { 1.0, 2.0, 3.0 };
    CHECK_NEAR(leg_ik((vec3_t){ 0.40, 0.0, -0.10 }, q), KIN_UNREACHABLE, 0,
               "too far");
    CHECK_NEAR(leg_ik((vec3_t){ 0.06, 0.0, 0.0 }, q), KIN_UNREACHABLE, 0,
               "too close");
    CHECK_NEAR(q[0] + q[1] + q[2], 6.0, 0, "q unchanged");
}

/* 6. Reachable points that violate one joint limit are rejected
 *    (one case per joint) and q is left untouched. */
static void test_out_of_range(void)
{
    double q[3] = { 1.0, 2.0, 3.0 };
    /* foot 52 deg to the side: coxa beyond +45 deg */
    CHECK_NEAR(leg_ik((vec3_t){ 0.10, 0.13, -0.10 }, q), KIN_OUT_OF_RANGE, 0,
               "coxa limit");
    /* foot high above the hip: femur beyond +90 deg */
    CHECK_NEAR(leg_ik((vec3_t){ 0.10, 0.0, 0.12 }, q), KIN_OUT_OF_RANGE, 0,
               "femur limit");
    /* foot right under the femur joint: knee folded beyond 2.6 rad */
    CHECK_NEAR(leg_ik((vec3_t){ 0.051, 0.0, -0.045 }, q), KIN_OUT_OF_RANGE, 0,
               "tibia limit");
    CHECK_NEAR(q[0] + q[1] + q[2], 6.0, 0, "q unchanged");
}

int main(void)
{
    test_reference_example();
    test_ik_then_fk();
    test_fk_then_ik();
    test_frames();
    test_unreachable();
    test_out_of_range();

    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return EXIT_FAILURE;
    }
    printf("All kinematics tests passed\n");
    return EXIT_SUCCESS;
}
