/*
 * main.c - Phase 3: the hexapod walks with a tripod gait, driven from the
 * keyboard. Physics (1 kHz), locomotion control (100 Hz) and rendering
 * share one loop here; in phase 4 each becomes its own periodic thread.
 *
 * Usage: ./hexapod [model.xml]
 * Keys:  arrows = forward/back/left/right, Q/E = turn left/right (hold),
 *        R = reset, Esc = quit.
 * Mouse: left drag = rotate, right drag = pan, wheel = zoom.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include "common.h"
#include "gait.h"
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

/* ---- Locomotion control ---------------------------------------------------
 * Phase 3: single thread, called from the physics loop every
 * CONTROL_DECIMATION steps. In phase 4 gait_step() moves to the coordinator
 * thread, leg_update() to the 6 leg threads, and leg_q becomes the shared
 * "desired angles" buffer that the physics thread copies into ctrl. */
#define CONTROL_DECIMATION (PHYSICS_HZ / CONTROL_HZ)   /* 10 physics steps */

static int          is_hexapod = 0;   /* 0 for the phase 0 test model */
static gait_state_t gait;
static body_cmd_t   key_cmd;          /* requested by the keyboard */
static double       leg_q[NUM_LEGS][JOINTS_PER_LEG];   /* desired angles */
static long         step_count = 0;   /* physics steps since reset */
static long         kin_errors = 0;   /* IK failures since reset */
static int          touch_adr[NUM_LEGS];   /* index in sensordata, -1 if absent */

static void control_tick(void)
{
    gait_step(&gait, key_cmd, 1.0 / CONTROL_HZ);           /* coordinator */
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        if (leg_update(leg, &gait, leg_q[leg]) != KIN_OK)  /* one leg */
            kin_errors++;            /* leg_q unchanged: last valid angles */
        for (int j = 0; j < JOINTS_PER_LEG; j++)
            d->ctrl[JOINTS_PER_LEG * leg + j] = leg_q[leg][j];
    }
}

/* Keyboard -> velocity command, polled once per frame. Holding a key keeps
 * the command, releasing it brings it back to zero (dead-man behaviour);
 * the coordinator then ramps the robot to a stop. */
static void read_keyboard_cmd(GLFWwindow *w)
{
#define KEY(k) (glfwGetKey(w, GLFW_KEY_##k) == GLFW_PRESS)
    key_cmd.vx = VX_MAX * (KEY(UP)   - KEY(DOWN));
    key_cmd.vy = VY_MAX * (KEY(LEFT) - KEY(RIGHT));
    key_cmd.wz = WZ_MAX * (KEY(Q)    - KEY(E));
#undef KEY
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

    /* Gait standing still; desired angles = "stand" servo targets. */
    gait_init(&gait);
    step_count = 0;
    kin_errors = 0;
    if (is_hexapod)
        for (int leg = 0; leg < NUM_LEGS; leg++)
            for (int j = 0; j < JOINTS_PER_LEG; j++)
                leg_q[leg][j] = d->ctrl[JOINTS_PER_LEG * leg + j];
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
        is_hexapod = (m->nu == NUM_JOINTS);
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
        read_keyboard_cmd(window);
        while (d->time < target) {
            /* control at 100 Hz, physics at 1 kHz */
            if (is_hexapod && step_count % CONTROL_DECIMATION == 0)
                control_tick();
            step_count++;
            mj_step(m, d);
        }

        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);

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

        char info[512];
        snprintf(info, sizeof(info),
                 "%.2f s\n%.4f m\n%d\n%.3f Nm\n"
                 "vx %+.2f  vy %+.2f  wz %+.2f\n%s  phase %.2f\n%ld\n"
                 "arrows move  Q/E turn  R reset  Esc quit",
                 d->time, height, feet, tau_max,
                 gait.cmd.vx, gait.cmd.vy, gait.cmd.wz,
                 gait.walking ? "walking " : "standing", gait.phase,
                 kin_errors);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
                    "Sim time\nHeight\nFeet down\nMax femur\n"
                    "Command\nGait\nIK errors\nKeys",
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
