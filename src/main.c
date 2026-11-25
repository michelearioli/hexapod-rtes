/*
 * main.c - Phase 0: load an MJCF model, advance it in real time and render it
 * with a camera that tracks a body.
 *
 * Single-threaded on purpose: physics and rendering share one loop here.
 * The real-time architecture (one periodic thread per task) arrives in phase 4.
 *
 * Usage: ./hexapod [model.xml]
 * Keys:  R = reset, T = tripod test, K = IK square demo, Esc = quit.
 * Mouse: left drag = rotate, right drag = pan, wheel = zoom.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include "common.h"
#include "kinematics.h"

#define DEFAULT_MODEL MODEL_DIR "/hexapod/hexapod.xml"
#define TRACKED_BODY  "torso"
#define MAX_LAG_S     0.1   /* if simulation lags more than this, resync clock */

/* MuJoCo state. File-scope because GLFW callbacks have no user argument. */
static mjModel   *m = NULL;
static mjData    *d = NULL;
static mjvCamera  cam;
static mjvOption  opt;
static mjvScene   scn;
static mjrContext con;

/* Mouse state for camera interaction. */
static int    btn_left = 0, btn_right = 0;
static double last_x = 0.0, last_y = 0.0;

/* Wall-clock instant corresponding to simulation time 0. */
static double wall_at_sim0 = 0.0;

/* Phase 1 tripod test (temporary, removed in phase 3): key T lifts legs 1,3,5
 * so the robot stands on legs 0,2,4 only, as during tripod walking. */
#define TRIPOD_LIFT 0.6     /* rad added to the femur target of lifted legs */
static int tripod_lifted = 0;
static int square_demo = 0;       /* phase 2 demo, see below */
static int touch_adr[NUM_LEGS];   /* index in sensordata, -1 if absent */

static void apply_tripod_test(void)
{
    if (m->nkey == 0 || m->nu < 3 * NUM_LEGS)
        return;                         /* not the hexapod model */
    const mjtNum *stand = m->key_ctrl;  /* ctrl of keyframe 0 ("stand") */
    for (int leg = 1; leg < NUM_LEGS; leg += 2) {
        int femur = 3 * leg + 1;
        d->ctrl[femur] = stand[femur] + (tripod_lifted ? TRIPOD_LIFT : 0.0);
    }
}

/* Phase 2 IK demo (temporary, removed in phase 3): key K lifts leg 0 and
 * moves its foot along a horizontal square, using only leg_ik(). The other
 * 5 legs keep the robot up. A green sphere shows the commanded point. */
#define SQUARE_LEG    0
#define SQUARE_PERIOD 4.0   /* s for one full square */
static vec3_t square_target;      /* current target, leg frame */

/* Point on the square at time t: 4 corners, linear interpolation. */
static vec3_t square_point(double t)
{
    static const vec3_t corner[4] = {
        { 0.12, -0.03, -0.05 }, { 0.18, -0.03, -0.05 },
        { 0.18,  0.03, -0.05 }, { 0.12,  0.03, -0.05 },
    };
    double s = fmod(t / SQUARE_PERIOD, 1.0) * 4.0;   /* 0..4 */
    int    k = (int)s;                               /* side index */
    double u = s - k;                                /* 0..1 on the side */
    vec3_t a = corner[k], b = corner[(k + 1) % 4];
    return (vec3_t){ a.x + u * (b.x - a.x),
                     a.y + u * (b.y - a.y),
                     a.z + u * (b.z - a.z) };
}

/* Called before every mj_step: IK -> servo targets of SQUARE_LEG. */
static void update_square_demo(void)
{
    if (!square_demo || m->nu < NUM_JOINTS)
        return;
    square_target = square_point(d->time);
    double q[JOINTS_PER_LEG];
    if (leg_ik(square_target, q) == KIN_OK)
        for (int j = 0; j < JOINTS_PER_LEG; j++)
            d->ctrl[JOINTS_PER_LEG * SQUARE_LEG + j] = q[j];
}

/* Put SQUARE_LEG back to its "stand" servo targets. */
static void stop_square_demo(void)
{
    square_demo = 0;
    if (m->nkey == 0 || m->nu < NUM_JOINTS)
        return;
    for (int j = 0; j < JOINTS_PER_LEG; j++) {
        int i = JOINTS_PER_LEG * SQUARE_LEG + j;
        d->ctrl[i] = m->key_ctrl[i];
    }
}

/* Leg-frame target -> world frame, through the current torso pose. */
static void square_target_world(int torso_id, mjtNum out[3])
{
    vec3_t pb = leg_to_body(SQUARE_LEG, square_target);
    mjtNum p_body[3] = { pb.x, pb.y, pb.z };
    mju_mulMatVec3(out, d->xmat + 9 * torso_id, p_body);  /* rotate */
    mju_addTo3(out, d->xpos + 3 * torso_id);              /* translate */
}

/* The robot geometry lives in two places: common.h (used by the IK) and the
 * MJCF model (used by the physics). Check at startup that they agree, so a
 * length changed in one file only cannot silently break the kinematics.
 * In the MJCF each segment body is offset from its parent by the length of
 * the previous segment: coxa body at BODY_RADIUS from the torso, femur body
 * at L_COXA, tibia body at L_FEMUR, foot site at L_TIBIA from the knee.
 * Returns the number of mismatches. */
static int check_model_geometry(void)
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
                fprintf(stderr, "model check: %s not found\n", name);
                errors++;
                continue;
            }
            const mjtNum *pos = m->body_pos + 3 * b;     /* rel. to parent */
            if (fabs(mju_norm3(pos) - offset[j]) > tol) {
                fprintf(stderr, "model check: %s offset %.4f, common.h %.4f\n",
                        name, mju_norm3(pos), offset[j]);
                errors++;
            }
            /* the hip must also sit at the mounting angle alpha_i */
            if (j == JOINT_COXA &&
                fabs(remainder(atan2(pos[1], pos[0]) - leg_mount_angle(leg),
                               2.0 * M_PI)) > tol) {
                fprintf(stderr, "model check: %s at wrong angle\n", name);
                errors++;
            }
            const mjtNum *range = m->jnt_range + 2 * jn;
            if (fabs(range[0] - kin_joint_min[j]) > tol ||
                fabs(range[1] - kin_joint_max[j]) > tol) {
                fprintf(stderr, "model check: %s range [%.3f %.3f], "
                        "common.h [%.3f %.3f]\n", name, range[0], range[1],
                        kin_joint_min[j], kin_joint_max[j]);
                errors++;
            }
        }
        snprintf(name, sizeof(name), "leg%d_foot", leg);
        int s = mj_name2id(m, mjOBJ_SITE, name);
        if (s < 0 || fabs(mju_norm3(m->site_pos + 3 * s) - L_TIBIA) > tol) {
            fprintf(stderr, "model check: %s missing or not at L_TIBIA\n", name);
            errors++;
        }
    }
    return errors;
}

/* Monotonic clock in seconds: unaffected by NTP or manual clock changes. */
static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

/* Reset to the first keyframe if the model has one, otherwise to qpos0. */
static void reset_sim(void)
{
    if (m->nkey > 0)
        mj_resetDataKeyframe(m, d, 0);
    else
        mj_resetData(m, d);
    mj_forward(m, d);          /* recompute derived quantities for rendering */
    wall_at_sim0 = now_s();
    tripod_lifted = 0;         /* keyframe ctrl has all legs down */
    square_demo   = 0;
}

/* ---- GLFW callbacks --------------------------------------------------------- */

static void on_key(GLFWwindow *w, int key, int scancode, int action, int mods)
{
    (void)scancode; (void)mods;
    if (action != GLFW_PRESS)
        return;
    switch (key) {
    case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(w, GLFW_TRUE); break;
    case GLFW_KEY_R:      reset_sim();                            break;
    case GLFW_KEY_T:           /* tripod and square demo are exclusive */
        stop_square_demo();
        tripod_lifted = !tripod_lifted;
        apply_tripod_test();
        break;
    case GLFW_KEY_K:
        if (square_demo) {
            stop_square_demo();
        } else {
            tripod_lifted = 0;
            apply_tripod_test();
            square_demo = 1;
        }
        break;
    default:                                                      break;
    }
}

static void on_mouse_button(GLFWwindow *w, int button, int action, int mods)
{
    (void)button; (void)action; (void)mods;
    btn_left  = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT)  == GLFW_PRESS;
    btn_right = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    glfwGetCursorPos(w, &last_x, &last_y);
}

static void on_mouse_move(GLFWwindow *w, double x, double y)
{
    double dx = x - last_x, dy = y - last_y;
    last_x = x;
    last_y = y;
    if (!btn_left && !btn_right)
        return;

    int width, height;
    glfwGetWindowSize(w, &width, &height);
    int action = btn_left ? mjMOUSE_ROTATE_V : mjMOUSE_MOVE_V;
    /* Displacement is normalized by window height, as MuJoCo expects. */
    mjv_moveCamera(m, action, dx / height, dy / height, &cam);
}

static void on_scroll(GLFWwindow *w, double xoff, double yoff)
{
    (void)w; (void)xoff;
    mjv_moveCamera(m, mjMOUSE_ZOOM, 0.0, -0.05 * yoff, &cam);
}

/* ---- main ------------------------------------------------------------------- */

int main(int argc, char **argv)
{
    const char *model_path = (argc > 1) ? argv[1] : DEFAULT_MODEL;

    /* 1. Load and compile the model. */
    char err[1000] = "";
    m = mj_loadXML(model_path, NULL, err, sizeof(err));
    if (!m) {
        fprintf(stderr, "Cannot load %s: %s\n", model_path, err);
        return EXIT_FAILURE;
    }
    /* Hexapod model (not the phase 0 test box): geometry must match common.h. */
    if (mj_name2id(m, mjOBJ_BODY, "leg0_coxa") >= 0) {
        int errors = check_model_geometry();
        if (errors) {
            fprintf(stderr, "%s does not match common.h (%d errors)\n",
                    model_path, errors);
            mj_deleteModel(m);
            return EXIT_FAILURE;
        }
        printf("Model geometry matches common.h\n");
    }
    d = mj_makeData(m);
    /* MuJoCo 4 counts are mjtSize (64-bit): cast to long for a portable %ld. */
    printf("MuJoCo %s, model '%s': nbody=%ld njnt=%ld nu=%ld, timestep=%.4f s\n",
           mj_versionString(), model_path, (long)m->nbody, (long)m->njnt,
           (long)m->nu, m->opt.timestep);

    /* 2. Window and OpenGL context (must exist before mjr_makeContext). */
    if (!glfwInit()) {
        fprintf(stderr, "Cannot initialize GLFW\n");
        return EXIT_FAILURE;
    }
    glfwWindowHint(GLFW_SAMPLES, 4);   /* 4x multisample anti-aliasing */
    GLFWwindow *window = glfwCreateWindow(1200, 900, "Hexapod RTES", NULL, NULL);
    if (!window) {
        fprintf(stderr, "Cannot create GLFW window\n");
        glfwTerminate();
        return EXIT_FAILURE;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);       /* vsync: render at most at monitor refresh */

    /* 3. Visualization structures. */
    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);
    mjr_defaultContext(&con);
    mjv_makeScene(m, &scn, 2000);              /* up to 2000 geoms */
    mjr_makeContext(m, &con, mjFONTSCALE_150);

    /* Camera that follows the tracked body (free camera if not found). */
    int body_id = mj_name2id(m, mjOBJ_BODY, TRACKED_BODY);
    if (body_id >= 0) {
        cam.type        = mjCAMERA_TRACKING;
        cam.trackbodyid = body_id;
    }
    cam.distance  = 1.0;
    cam.elevation = -20.0;
    cam.azimuth   = 135.0;

    /* Foot contact sensors "leg<i>_touch": cache their sensordata address. */
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        char name[32];
        snprintf(name, sizeof(name), "leg%d_touch", leg);
        int id = mj_name2id(m, mjOBJ_SENSOR, name);
        touch_adr[leg] = (id >= 0) ? (int)m->sensor_adr[id] : -1;
    }
    int foot_site = mj_name2id(m, mjOBJ_SITE, "leg0_foot");  /* SQUARE_LEG */

    glfwSetKeyCallback(window, on_key);
    glfwSetMouseButtonCallback(window, on_mouse_button);
    glfwSetCursorPosCallback(window, on_mouse_move);
    glfwSetScrollCallback(window, on_scroll);

    reset_sim();

    /* 4. Main loop: catch the simulation up to wall-clock time, then render. */
    while (!glfwWindowShouldClose(window)) {
        double target = now_s() - wall_at_sim0;   /* sim time we should be at */

        /* If we fell too far behind (window dragged, slow frame), do not try
         * to catch up with hundreds of steps: shift the reference instead. */
        if (target - d->time > MAX_LAG_S) {
            wall_at_sim0 = now_s() - d->time;
            target = d->time;
        }
        while (d->time < target) {
            update_square_demo();      /* 1 kHz, like a real servo loop */
            mj_step(m, d);
        }

        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);

        /* Square demo: draw the commanded point and measure how far the
         * real foot is from it (servo lag + IK/model mismatch). */
        double foot_err = 0.0;
        if (square_demo && body_id >= 0 && foot_site >= 0) {
            mjtNum pw[3];
            square_target_world(body_id, pw);
            foot_err = mju_dist3(pw, d->site_xpos + 3 * foot_site);
            if (scn.ngeom < scn.maxgeom) {
                const mjtNum size[3] = { 0.006, 0.0, 0.0 };
                const float  rgba[4] = { 0.1f, 1.0f, 0.2f, 0.8f };
                mjv_initGeom(&scn.geoms[scn.ngeom++], mjGEOM_SPHERE,
                             size, pw, NULL, rgba);
            }
        }

        mjr_render(viewport, &scn, &con);

        /* Height of the tracked body: used to check the "stand" pose. */
        double height = (body_id >= 0) ? d->xpos[3 * body_id + 2] : 0.0;
        /* Feet in contact and largest femur torque (the most loaded joint). */
        int feet = 0;
        double tau_max = 0.0;
        for (int leg = 0; leg < NUM_LEGS; leg++) {
            if (touch_adr[leg] >= 0 && d->sensordata[touch_adr[leg]] > 0.0)
                feet++;
            if (m->nu >= 3 * NUM_LEGS)
                tau_max = fmax(tau_max, fabs(d->actuator_force[3 * leg + 1]));
        }

        char info[256];
        snprintf(info, sizeof(info),
                 "%.2f s\n%.4f m\n%d\n%.3f Nm\n%.1f mm\n"
                 "R reset  T tripod  K square  Esc quit",
                 d->time, height, feet, tau_max, foot_err * 1000.0);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
                    "Sim time\nHeight\nFeet down\nMax femur\nFoot error\nKeys",
                    info, &con);

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    /* 5. Cleanup in reverse order of creation. */
    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    mj_deleteData(d);
    mj_deleteModel(m);
    glfwTerminate();
    return EXIT_SUCCESS;
}
