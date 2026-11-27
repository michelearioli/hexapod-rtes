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
 *        B = battery fault, L = CPU overload,
 *        1-6 = break leg 0-5,
 *        R = reset faults, T = restart,
 *        Esc = quit.
 * Mouse: left drag = rotate, right drag = pan, wheel = zoom.
 */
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

/* Supervisor causes as text for the overlay, e.g. ": battery low". */
static void cause_text(unsigned causes, unsigned broken_legs,
                       char *buf, size_t size)
{
    static const struct { unsigned bit; const char *name; } cause[] = {
        { CAUSE_BATTERY_CRITICAL, "battery critical" },
        { CAUSE_BATTERY_LOW,      "battery low" },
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

/* At exit: the health of every task, for the experiments (the overlay
 * only shows the control loop). Wait = on a barrier (coordinator), on
 * sim_mutex (physics) or on the battery mutex (supervisor). */
static void print_health_summary(void)
{
    static const char *name[TASK_COUNT] = {
        [TASK_PHYSICS] = "physics",       [TASK_COORD] = "coordinator",
        [TASK_ESTIMATOR] = "estimator",   [TASK_SUPERVISOR] = "supervisor",
        [TASK_MONITOR] = "monitor",       [TASK_LOAD] = "cpu_load",
        [TASK_LEG0] = "leg0", "leg1", "leg2", "leg3", "leg4", "leg5",
    };
    printf("\n%s, priority inheritance %s\n", rt_policy_name(),
           USE_PRIORITY_INHERITANCE ? "on" : "off");
    printf("%-12s %8s %7s %7s %10s %10s %10s\n", "task", "jobs", "missed",
           "skipped", "max resp", "max wait", "max lat");
    for (int t = 0; t < TASK_COUNT; t++) {
        task_health_t h = health_get(t);
        printf("%-12s %8ld %7ld %7ld %8.0f us %7.0f us %7.0f us\n", name[t],
               h.cycles, h.misses, h.skipped, h.max_resp_ns / 1e3,
               h.max_wait_ns / 1e3, h.max_latency_ns / 1e3);
    }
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
    const faults_t none = { 0 };
    switch (key) {
    case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(w, GLFW_TRUE); break;
    case GLFW_KEY_B:      f.battery_fast = 1; faults_set(&f);     break;
    case GLFW_KEY_L:      f.cpu_overload = 1; faults_set(&f);     break;
    case GLFW_KEY_1: case GLFW_KEY_2: case GLFW_KEY_3:
    case GLFW_KEY_4: case GLFW_KEY_5: case GLFW_KEY_6:
        f.broken_legs |= 1u << (key - GLFW_KEY_1);   /* key 1 -> leg 0 */
        faults_set(&f);
        break;
    case GLFW_KEY_R:      faults_set(&none); reset_request_faults(); break;
    case GLFW_KEY_T:      faults_set(&none); reset_request_all();    break;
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
    /* Hexapod model, or the phase 0 test box (physics only). Geometry and
     * timestep are checked against common.h by tests/test_model.c. */
    int is_hexapod = mj_name2id(m, mjOBJ_BODY, "leg0_coxa") >= 0 &&
                     m->nu == NUM_JOINTS;
    if (is_hexapod && estimator_init(m) != 0)
        return EXIT_FAILURE;
    d = mj_makeData(m);
    m_draw = mj_copyModel(NULL, m);
    d_draw = mj_makeData(m_draw);
    /* MuJoCo 4 counts are mjtSize (64-bit): cast to long for a portable %ld. */
    printf("MuJoCo %s, model '%s': nbody=%ld njnt=%ld nu=%ld, timestep=%.4f s\n",
           mj_versionString(), model_path, (long)m->nbody, (long)m->njnt,
           (long)m->nu, m->opt.timestep);
    printf("Keys: arrows move, Q/E turn, B battery, L overload, "
           "1-6 break leg, R reset faults, T restart, Esc quit\n");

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
         * thanks to PRIO_INHERIT: it must be as short as possible. */
        sim_lock();
        mjv_copyData(d_draw, m_draw, d);
        sim_unlock();
        mjv_updateScene(m_draw, d_draw, &opt, NULL, &cam, mjCAT_ALL, &scn);

        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        mjr_render(viewport, &scn, &con);

        /* Overlay, three lines: what the supervisor decided, the battery,
         * and the health of the control loop (coordinator + 6 legs). The
         * detail of every task goes to the CSV telemetry, not here. */
        system_state_t sys;
        system_state_read(&sys);
        char causes[96];
        cause_text(sys.causes, sys.broken_legs, causes, sizeof(causes));
        task_health_t co = health_get(TASK_COORD);
        long misses = co.misses, worst = co.max_resp_ns;
        for (int leg = 0; leg < NUM_LEGS; leg++) {
            task_health_t lh = health_get(TASK_LEG0 + leg);
            misses += lh.misses;
            if (lh.max_resp_ns > worst)
                worst = lh.max_resp_ns;
        }
        char info[256];
        snprintf(info, sizeof(info), "%s%s\n%.1f %%\n%ld missed, worst %.0f us",
                 sys_mode_name(sys.mode), causes, battery_get() * 100.0,
                 misses, worst / 1e3);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
                    "State\nBattery\nControl", info, &con);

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
    print_health_summary();

    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    mj_deleteData(d_draw);
    mj_deleteModel(m_draw);
    mj_deleteData(d);
    mj_deleteModel(m);
    glfwTerminate();
    return EXIT_SUCCESS;
}
