/*
 * main.c - Loads the model, creates the real-time threads, then becomes the
 * (non real-time) user interface: keyboard, rendering, overlay.
 *
 * Threads: supervisor (50 Hz), physics (1 kHz, own core), gait
 * coordinator (100 Hz), 6 legs (released by the coordinator through
 * barriers), state estimator (200 Hz), CPU load (50 Hz) and monitor
 * (5 Hz), all SCHED_FIFO.
 * main never writes mjData: it reads it under sim_mutex to draw, and
 * sends commands and injected faults through shared_state.
 *
 * Usage: ./hexapod [model.xml]
 * Keys:  arrows = forward/back/left/right, Q/E = turn left/right (hold),
 *        B = battery fault, P = push, L = CPU overload,
 *        1-6 = break leg 0-5,
 *        R = reset faults, T = restart,
 *        Esc = quit.
 * Mouse: left drag = rotate, right drag = pan, wheel = zoom.
 */
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include "common.h"
#include "cpu_load_thread.h"
#include "gait.h"
#include "gait_thread.h"
#include "kinematics.h"
#include "monitor.h"
#include "physics_thread.h"
#include "rt_utils.h"
#include "shared_state.h"
#include "state_estimator.h"
#include "supervisor.h"

#define DEFAULT_MODEL MODEL_DIR "/hexapod/hexapod.xml"
#define TRACKED_BODY  "torso"

/* MuJoCo state. File-scope because GLFW callbacks have no user argument. */
static mjModel   *m = NULL;
static mjData    *d = NULL;
/* main's private copies, used only for drawing: the physics changes m
 * (servo gains) and d, the renderer never touches the originals. */
static mjModel   *m_draw = NULL;
static mjData    *d_draw = NULL;
static mjvCamera  cam;
static mjvOption  opt;
static mjvScene   scn;
static mjrContext con;

/* Mouse state for camera interaction. */
static int    btn_left = 0, btn_right = 0;
static double last_x = 0.0, last_y = 0.0;

/* Keyboard -> velocity command, polled once per frame. Holding a key keeps
 * the command, releasing it brings it back to zero (dead-man behaviour);
 * the coordinator then ramps the robot to a stop. */
static body_cmd_t read_keyboard_cmd(GLFWwindow *w)
{
    body_cmd_t c;
#define KEY(k) (glfwGetKey(w, GLFW_KEY_##k) == GLFW_PRESS)
    c.vx = VX_MAX * (KEY(UP)   - KEY(DOWN));
    c.vy = VY_MAX * (KEY(LEFT) - KEY(RIGHT));
    c.wz = WZ_MAX * (KEY(Q)    - KEY(E));
#undef KEY
    return c;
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

/* Supervisor causes as text for the overlay, e.g. ": push, battery low". */
static void cause_text(unsigned causes, unsigned broken_legs,
                       char *buf, size_t size)
{
    static const struct { unsigned bit; const char *name; } cause[] = {
        { CAUSE_BATTERY_CRITICAL, "battery critical" },
        { CAUSE_BATTERY_LOW,      "battery low" },
        { CAUSE_PUSH,             "push" },
        { CAUSE_OVERLOAD,         "CPU overload" },
        { CAUSE_LEG_BROKEN,       "broken leg" },
    };
    size_t len = 0;
    buf[0] = '\0';
    for (size_t i = 0; i < sizeof(cause) / sizeof(cause[0]); i++)
        if ((causes & cause[i].bit) && len < size)
            len += snprintf(buf + len, size - len, "%s%s",
                            len ? ", " : ": ", cause[i].name);
    for (int leg = 0; leg < NUM_LEGS; leg++)    /* which ones */
        if ((broken_legs & (1u << leg)) && len < size)
            len += snprintf(buf + len, size - len, " %d", leg);
}

/* R and T remove the faults that are a state. push_count is an event
 * counter: setting it back to 0 would look like a new push to the
 * physics, so it is kept. */
static faults_t faults_cleared(faults_t f)
{
    faults_t c = { 0 };
    c.push_count = f.push_count;
    return c;
}

/* ---- GLFW callbacks --------------------------------------------------------- */

/* Faults are injected here and only here (main is the only writer of
 * faults_t): the threads that apply them read a copy. */
static void on_key(GLFWwindow *w, int key, int scancode, int action, int mods)
{
    (void)scancode; (void)mods;
    if (action != GLFW_PRESS)
        return;
    faults_t f = faults_get();
    const faults_t cleared = faults_cleared(f);
    switch (key) {
    case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(w, GLFW_TRUE); break;
    case GLFW_KEY_B:      f.battery_fast = 1; faults_set(&f);     break;
    case GLFW_KEY_P:      f.push_count++;     faults_set(&f);     break;
    case GLFW_KEY_L:      f.cpu_overload = 1; faults_set(&f);     break;
    case GLFW_KEY_1: case GLFW_KEY_2: case GLFW_KEY_3:
    case GLFW_KEY_4: case GLFW_KEY_5: case GLFW_KEY_6:
        f.broken_legs |= 1u << (key - GLFW_KEY_1);   /* key 1 -> leg 0 */
        faults_set(&f);
        break;
    case GLFW_KEY_R:      faults_set(&cleared); reset_request_faults(); break;
    case GLFW_KEY_T:      faults_set(&cleared); reset_request_all();    break;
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
    mjv_moveCamera(m_draw, action, dx / height, dy / height, &cam);
}

static void on_scroll(GLFWwindow *w, double xoff, double yoff)
{
    (void)w; (void)xoff;
    mjv_moveCamera(m_draw, mjMOUSE_ZOOM, 0.0, -0.05 * yoff, &cam);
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
    int is_hexapod = 0;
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
        if (is_hexapod && estimator_init(m) != 0) {
            mj_deleteModel(m);
            return EXIT_FAILURE;
        }
    }
    /* The physics thread advances 1 ms per 1 ms period: the model timestep
     * must match, or simulated time would run faster/slower than real. */
    if (fabs(m->opt.timestep - 1.0 / PHYSICS_HZ) > 1e-12) {
        fprintf(stderr, "timestep %.4f s, expected %.4f s (PHYSICS_HZ)\n",
                m->opt.timestep, 1.0 / PHYSICS_HZ);
        mj_deleteModel(m);
        return EXIT_FAILURE;
    }
    d = mj_makeData(m);
    m_draw = mj_copyModel(NULL, m);
    d_draw = mj_makeData(m_draw);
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
    mjv_makeScene(m_draw, &scn, 2000);         /* up to 2000 geoms */
    mjr_makeContext(m_draw, &con, mjFONTSCALE_150);

    /* Camera that follows the tracked body (free camera if not found). */
    int body_id = mj_name2id(m, mjOBJ_BODY, TRACKED_BODY);
    if (body_id >= 0) {
        cam.type        = mjCAMERA_TRACKING;
        cam.trackbodyid = body_id;
    }
    cam.distance  = 1.0;
    cam.elevation = -20.0;
    cam.azimuth   = 135.0;

    glfwSetKeyCallback(window, on_key);
    glfwSetMouseButtonCallback(window, on_mouse_button);
    glfwSetCursorPosCallback(window, on_mouse_move);
    glfwSetScrollCallback(window, on_scroll);

    /* 4. Real-time setup. Lock all memory pages in RAM: a page fault in a
     *    real-time thread (first touch, or a page swapped out) would stall
     *    it for an unbounded time. Needs the memlock limit (see README). */
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
        perror("WARNING: mlockall");
    if (rt_keep_cpus_awake() == 0)
        printf("CPU idle states limited (/dev/cpu_dma_latency = 0)\n");

    shared_init();
    mj_forward(m, d);          /* valid derived quantities for the first frame */
    reset_request_all();       /* physics and coordinator start from "stand" */

    /* Desired angles start at the "stand" servo targets, so the physics
     * has valid angles before the legs write the first ones. */
    if (is_hexapod)
        for (int leg = 0; leg < NUM_LEGS; leg++)
            leg_angles_set(leg, m->key_ctrl + JOINTS_PER_LEG * leg);

    /* main + physics, + coordinator, 6 legs, estimator, supervisor and
     * monitor, CPU load for the hexapod */
    start_barrier_init(2 + (is_hexapod ? 5 + NUM_LEGS : 0));

    physics_args_t pargs = { m, d, is_hexapod };
    pthread_t physics, coordinator, estimator, supervisor, monitor, load;
    pthread_t legs[NUM_LEGS];
    static const int leg_id[NUM_LEGS] = { 0, 1, 2, 3, 4, 5 };  /* thread args */
    if (rt_thread_create(&physics, "physics", physics_thread, &pargs,
                         PRIO_PHYSICS, CPU_PHYSICS) != 0)
        return EXIT_FAILURE;
    if (is_hexapod) {
        if (rt_thread_create(&coordinator, "coordinator", coordinator_thread,
                             NULL, PRIO_COORD, CPU_SHARED) != 0)
            return EXIT_FAILURE;
        for (int leg = 0; leg < NUM_LEGS; leg++) {
            char name[16];
            snprintf(name, sizeof(name), "leg%d", leg);
            if (rt_thread_create(&legs[leg], name, leg_thread,
                                 (void *)&leg_id[leg], PRIO_LEG, CPU_SHARED) != 0)
                return EXIT_FAILURE;
        }
        if (rt_thread_create(&estimator, "estimator", estimator_thread,
                             &pargs, PRIO_ESTIMATOR, CPU_SHARED) != 0)
            return EXIT_FAILURE;
        if (rt_thread_create(&supervisor, "supervisor", supervisor_thread,
                             NULL, PRIO_SUPERVISOR, CPU_SHARED) != 0)
            return EXIT_FAILURE;
        if (rt_thread_create(&load, "cpu_load", cpu_load_thread,
                             NULL, PRIO_LOAD, CPU_SHARED) != 0)
            return EXIT_FAILURE;
        if (rt_thread_create(&monitor, "monitor", monitor_thread,
                             NULL, PRIO_MONITOR, CPU_SHARED) != 0)
            return EXIT_FAILURE;
    }

    /* All threads created. First release in 10 ms, the same for all:
     * enough for every thread to leave the barrier and go to sleep. */
    start_time_set(10 * 1000000L);
    start_barrier_wait();

    /* 5. User interface loop (not real-time, paced by vsync). */
    while (!glfwWindowShouldClose(window)) {
        cmd_set(read_keyboard_cmd(window));

        /* Critical section: only a copy of the state (mjv_copyData skips
         * the arrays drawing does not need). mjv_updateScene, which walks
         * every geom, and the drawing run after the unlock, on the copy.
         * This is the section the physics may wait for, at priority 80
         * thanks to PRIO_INHERIT: it must be as short as possible. The
         * overlay values come from the robot state (rwlock). */
        sim_lock();
        mjv_copyData(d_draw, m_draw, d);
        sim_unlock();
        mjv_updateScene(m_draw, d_draw, &opt, NULL, &cam, mjCAT_ALL, &scn);

        robot_state_t rs;
        robot_state_read(&rs);
        system_state_t sys;
        system_state_read(&sys);
        double battery = battery_get();
        faults_t faults = faults_get();
        char causes[96];
        cause_text(sys.causes, sys.broken_legs, causes, sizeof(causes));
        /* Highest gyro peak seen, to calibrate GYRO_SPIKE: compare the
         * value while walking with the one after P. Cleared by R and T. */
        static double gyro_max = 0.0;
        if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS ||
            glfwGetKey(window, GLFW_KEY_T) == GLFW_PRESS)
            gyro_max = 0.0;
        gyro_max = fmax(gyro_max, rs.gyro_peak);
        double tau_max = 0.0;
        for (int leg = 0; leg < NUM_LEGS; leg++)
            tau_max = fmax(tau_max, fabs(rs.torque[JOINTS_PER_LEG * leg + JOINT_FEMUR]));

        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        mjr_render(viewport, &scn, &con);

        /* Health: physics, coordinator, and the worst of the 6 legs. */
        task_health_t ph = health_get(TASK_PHYSICS);
        task_health_t co = health_get(TASK_COORD);
        task_health_t es = health_get(TASK_ESTIMATOR);
        task_health_t su = health_get(TASK_SUPERVISOR);
        task_health_t mo = health_get(TASK_MONITOR);
        task_health_t lo = health_get(TASK_LOAD);
        long leg_miss = 0, leg_max = 0;
        for (int leg = 0; leg < NUM_LEGS; leg++) {
            task_health_t lh = health_get(TASK_LEG0 + leg);
            leg_miss += lh.misses;
            if (lh.max_resp_ns > leg_max)
                leg_max = lh.max_resp_ns;
        }
        body_cmd_t c = cmd_get();
        char info[1024];
        snprintf(info, sizeof(info),
                 "%s%s  (speed x%.1f%s%s)\n%.1f %%%s\n"
                 "%.2f s\n%.4f m  (legs %.4f m)\n%d\n%.3f Nm\n"
                 "roll %+.1f deg  pitch %+.1f deg  gyro %.2f rad/s "
                 "(max %.2f)\n"
                 "vx %+.2f  vy %+.2f  wz %+.2f\n%s\n"
                 "%ld missed, %ld skipped, max %.0f us  "
                 "(latency %.0f, lock wait %.0f)\n"
                 "%ld missed, %ld skipped, max %.0f us\n"
                 "max wait at B %.0f us\n"
                 "%ld missed, worst max %.0f us\n"
                 "%ld missed, %ld skipped, max %.0f us\n"
                 "%ld missed, %ld skipped, max %.0f us\n"
                 "%ld missed, %ld skipped, max %.0f us\n"
                 "%s, %ld missed, %ld skipped, max %.0f us\n"
                 "arrows move  Q/E turn  B battery  P push  L overload  "
                 "1-6 break leg  "
                 "R reset faults  "
                 "T restart  Esc quit",
                 sys_mode_name(sys.mode), causes,
                 sys.speed_scale, sys.sit ? ", sit" : "",
                 sys.servos_off ? ", servos off" : "",
                 battery * 100.0, faults.battery_fast ? "  (fast drain)" : "",
                 rs.time, rs.height, robot_leg_height(&rs, sys.broken_legs),
                 rs.feet_down, tau_max,
                 rs.roll * 180.0 / M_PI, rs.pitch * 180.0 / M_PI,
                 rs.gyro_peak, gyro_max,
                 c.vx, c.vy, c.wz,
                 rt_policy_name(),
                 ph.misses, ph.skipped, ph.max_resp_ns / 1e3,
                 ph.max_latency_ns / 1e3, ph.max_wait_ns / 1e3,
                 co.misses, co.skipped, co.max_resp_ns / 1e3,
                 co.max_wait_ns / 1e3,
                 leg_miss, leg_max / 1e3,
                 es.misses, es.skipped, es.max_resp_ns / 1e3,
                 su.misses, su.skipped, su.max_resp_ns / 1e3,
                 mo.misses, mo.skipped, mo.max_resp_ns / 1e3,
                 faults.cpu_overload ? "prio 78" : "prio 40",
                 lo.misses, lo.skipped, lo.max_resp_ns / 1e3);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
                    "State\nBattery\n"
                    "Sim time\nHeight\nFeet down\nMax femur\nAttitude\n"
                    "Command\nScheduler\nPhysics\nCoordinator\n\n"
                    "Legs\nEstimator\nSupervisor\nMonitor\nCPU load\nKeys",
                    info, &con);

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    /* 6. Stop the threads, wait for them, then free in reverse order. */
    /* The coordinator sees running = 0, publishes stop, and it and the
     * legs all leave right after barrier A. */
    shared_stop();
    pthread_join(physics, NULL);
    if (is_hexapod) {
        pthread_join(coordinator, NULL);
        for (int leg = 0; leg < NUM_LEGS; leg++)
            pthread_join(legs[leg], NULL);
        pthread_join(estimator, NULL);
        pthread_join(supervisor, NULL);
        pthread_join(monitor, NULL);
        pthread_join(load, NULL);
    }

    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    rt_release_cpus();
    mj_deleteData(d_draw);
    mj_deleteModel(m_draw);
    mj_deleteData(d);
    mj_deleteModel(m);
    glfwTerminate();
    return EXIT_SUCCESS;
}
