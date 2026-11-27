/*
 * test_model.c - The robot geometry lives in two places: common.h (used by
 * the IK) and the MJCF model (used by the physics). This test loads
 * hexapod.xml and checks that they agree, so a length changed in one file
 * only cannot silently break the kinematics. It also checks the timestep:
 * the physics thread advances one timestep per 1 ms period, so it must be
 * 1/PHYSICS_HZ or simulated time would run faster/slower than real time.
 *
 * In the MJCF each segment body is offset from its parent by the length of
 * the previous segment: coxa body at BODY_RADIUS from the torso, femur body
 * at L_COXA, tibia body at L_FEMUR, foot site at L_TIBIA from the knee.
 * Run with: ctest --test-dir build   or   ./build/test_model
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <mujoco/mujoco.h>

#include "common.h"
#include "kinematics.h"

#define MODEL MODEL_DIR "/hexapod/hexapod.xml"

/* Returns the number of mismatches. */
static int check_model_geometry(const mjModel *m)
{
    static const char  *seg[JOINTS_PER_LEG] = { "coxa", "femur", "tibia" };
    static const double offset[JOINTS_PER_LEG] = { BODY_RADIUS, L_COXA, L_FEMUR };
    const double tol = 1e-6;
    int errors = 0;
    char name[32];

    for (int leg = 0; leg < NUM_LEGS; leg++) {
        for (int j = 0; j < JOINTS_PER_LEG; j++) {
            snprintf(name, sizeof(name), "leg%d_%s", leg, seg[j]);
            int b  = mj_name2id(m, mjOBJ_BODY, name);
            int jn = mj_name2id(m, mjOBJ_JOINT, name);
            if (b < 0 || jn < 0) {
                printf("FAIL %s not found\n", name);
                errors++;
                continue;
            }
            const mjtNum *pos = m->body_pos + 3 * b;     /* rel. to parent */
            if (fabs(mju_norm3(pos) - offset[j]) > tol) {
                printf("FAIL %s offset %.4f, common.h %.4f\n",
                       name, mju_norm3(pos), offset[j]);
                errors++;
            }
            /* the hip must also sit at the mounting angle alpha_i */
            if (j == JOINT_COXA &&
                fabs(remainder(atan2(pos[1], pos[0]) - leg_mount_angle(leg),
                               2.0 * M_PI)) > tol) {
                printf("FAIL %s at wrong angle\n", name);
                errors++;
            }
            const mjtNum *range = m->jnt_range + 2 * jn;
            if (fabs(range[0] - kin_joint_min[j]) > tol ||
                fabs(range[1] - kin_joint_max[j]) > tol) {
                printf("FAIL %s range [%.3f %.3f], common.h [%.3f %.3f]\n",
                       name, range[0], range[1],
                       kin_joint_min[j], kin_joint_max[j]);
                errors++;
            }
        }
        snprintf(name, sizeof(name), "leg%d_foot", leg);
        int s = mj_name2id(m, mjOBJ_SITE, name);
        if (s < 0 || fabs(mju_norm3(m->site_pos + 3 * s) - L_TIBIA) > tol) {
            printf("FAIL %s missing or not at L_TIBIA\n", name);
            errors++;
        }
    }
    return errors;
}

int main(void)
{
    char err[1000] = "";
    mjModel *m = mj_loadXML(MODEL, NULL, err, sizeof(err));
    if (!m) {
        printf("FAIL cannot load %s: %s\n", MODEL, err);
        return EXIT_FAILURE;
    }
    int errors = check_model_geometry(m);
    if (fabs(m->opt.timestep - 1.0 / PHYSICS_HZ) > 1e-12) {
        printf("FAIL timestep %.4f s, expected %.4f s (PHYSICS_HZ)\n",
               m->opt.timestep, 1.0 / PHYSICS_HZ);
        errors++;
    }
    mj_deleteModel(m);

    if (errors) {
        printf("%d check(s) FAILED: %s does not match common.h\n", errors, MODEL);
        return EXIT_FAILURE;
    }
    printf("Model geometry matches common.h\n");
    return EXIT_SUCCESS;
}
