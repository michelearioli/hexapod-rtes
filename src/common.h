/*
 * common.h - Project-wide parameters: robot geometry, and later thread
 * periods, priorities and fault thresholds. One place to tune everything.
 *
 * The geometry MUST match models/hexapod/hexapod.xml.
 */
#ifndef COMMON_H
#define COMMON_H

/* ---- Robot geometry (SI units: m, rad) ---------------------------------- */
#define NUM_LEGS        6
#define JOINTS_PER_LEG  3
#define NUM_JOINTS      (NUM_LEGS * JOINTS_PER_LEG)   /* 18 */

#define BODY_RADIUS     0.10    /* body center -> hip (coxa joint) */
#define L_COXA          0.05    /* L1: coxa joint -> femur joint */
#define L_FEMUR         0.08    /* L2: femur joint -> knee */
#define L_TIBIA         0.12    /* L3: knee -> foot center */

/* Joint index inside a leg; actuator/ctrl index is JOINTS_PER_LEG*leg + j. */
enum { JOINT_COXA = 0, JOINT_FEMUR = 1, JOINT_TIBIA = 2 };

/* Joint limits (rad): same values as the joint "range" in the MJCF.
 * Both copies are checked against each other at startup (main.c). */
#define COXA_MIN   (-0.785)
#define COXA_MAX     0.785
#define FEMUR_MIN  (-1.0)
#define FEMUR_MAX    1.57
#define TIBIA_MIN    0.0
#define TIBIA_MAX    2.6

/* ---- Stance and gait ----------------------------------------------------- */
#define STAND_REACH     0.15    /* neutral foot: x in the leg frame (m) */
#define STAND_HEIGHT    0.10    /* neutral foot: hip above the foot center (m) */
#define STEP_HEIGHT     0.03    /* foot lift during swing (m) */
#define GAIT_PERIOD     1.0     /* duration of one full gait cycle (s) */
#define SIT_HEIGHT      0.01    /* hip above foot when seated: the torso
                                   plate is 1 cm above the ground (m) */
#define HEIGHT_RATE     0.05    /* sit down / stand up speed (m/s) */

/* Command limits, checked in Python and in tests/test_gait.c: every foot
 * target stays inside the joint limits for any combination of them. */
#define VX_MAX          0.15    /* forward speed (m/s) */
#define VY_MAX          0.10    /* lateral speed (m/s) */
#define WZ_MAX          0.80    /* yaw rate (rad/s) */
#define ACC_LIN_MAX     0.30    /* command ramp, linear (m/s^2) */
#define ACC_ANG_MAX     1.60    /* command ramp, angular (rad/s^2) */

/* ---- Timing -------------------------------------------------------------- */
#define PHYSICS_HZ      1000    /* = 1 / MJCF timestep (checked at startup) */
#define CONTROL_HZ      100     /* gait coordinator and legs */
#define ESTIMATOR_HZ    200     /* sensor reading -> robot state */
#define SUPERVISOR_HZ   50      /* fault detection, state machine */
#define MONITOR_HZ      5       /* battery model (later: telemetry) */
#define LOAD_HZ         50      /* CPU load thread */
#define NSEC_PER_SEC    1000000000L

/* ---- Battery and supervisor thresholds ----------------------------------- */
/* Charge as a fraction 0..1. Drain per second = IDLE + TORQUE * sum|tau|.
 * Standing (sum|tau| ~ 2 Nm) this is ~0.1 %/s: about 13 minutes from full
 * to BATTERY_LOW. Fault B multiplies it by BATTERY_FAST_FACTOR (~25 s). */
#define BATTERY_DRAIN_IDLE    0.0005   /* electronics (1/s) */
#define BATTERY_DRAIN_TORQUE  0.0002   /* servos (1/s per Nm) */
#define BATTERY_FAST_FACTOR   30.0     /* fault B: accelerated drain */
#define BATTERY_LOW           0.30     /* below: DEGRADED, slower */
#define BATTERY_CRITICAL      0.10     /* below: EMERGENCY, sit down */
#define SEATED_TOL            0.01     /* seated if measured height is
                                          below SIT_HEIGHT + this (m) */
#define SPEED_SCALE_DEGRADED  0.5      /* max speed factor when DEGRADED */

/* ---- Push (fault P) and its detection ------------------------------------ */
/* A shove from the side and from above: lateral force + roll torque.
 * The legs are stiff: the body only rolls if the moment about the line of
 * the far feet lifts the near side. That line depends on the support:
 *   6 feet (standing):  ~ m g * 0.22 m  ~ 3.3 Nm
 *   3 feet (tripod):    ~ m g * 0.125 m ~ 1.9 Nm
 * Applied: FORCE * 0.11 m (height) + TORQUE ~ 4.1 Nm: one push tilts the
 * robot and it lands back. Several pushes in a row add up and can flip it
 * over, as they would on a real robot.
 * FORCE stays below the foot friction limit (mu m g ~ 15 N). */
#define PUSH_FORCE      10.0    /* N, along the body y axis */
#define PUSH_TORQUE     3.0     /* Nm, rolls the body the same way */
#define PUSH_DURATION   0.2     /* s */

/* Detection on |roll rate, pitch rate| (yaw is excluded: turning with Q/E
 * is not a fault). TO BE CALIBRATED with the overlay "max" value. */
#define GYRO_SPIKE      0.8     /* rad/s: above -> push detected
                                   (walking peaks measured: <= 0.26) */
#define GYRO_CALM       0.3     /* rad/s: below -> calm again */
#define ATT_CALM        0.087   /* rad (5 deg): roll and pitch below */
#define CALM_TIME       1.0     /* s of calm before walking again */

/* ---- CPU overload (fault L) and its detection ---------------------------- */
/* The load thread burns LOAD_BUSY of its own CPU time every period, at
 * PRIO_LOAD; with fault L it raises itself to PRIO_LOAD_HIGH: above the
 * coordinator and the legs, below the physics and the supervisor. */
#define LOAD_BUSY_NS      (14 * 1000000L)  /* 14 ms of CPU every 20 ms */
#define OVERLOAD_CYCLES   5      /* supervisor cycles in a row with new
                                    control deadline misses -> overload */
#define OVERLOAD_CLEAR    1.0    /* s without misses -> overload over */

/* ---- Broken leg (faults 1-6) and its detection --------------------------- */
/* A healthy servo follows its target within a few hundredths of a radian
 * (tau/kp ~ 0.45/20 = 0.02 rad standing, more for a moment in a push). A
 * leg with no torque folds under the body or hangs: much more. */
#define LEG_ERR_MAX       0.30   /* rad: |desired - measured|, worst joint */
#define LEG_ERR_CYCLES    5      /* supervisor cycles in a row (100 ms) */
#define LEG_GRACE         1.0    /* s after start/reset without the check:
                                    the servos are still reaching their
                                    targets (e.g. after servos off) */

/* ---- Real-time scheduling ------------------------------------------------ */
/* 1: SCHED_FIFO with the priorities below. 0: SCHED_OTHER (default Linux
 * scheduler), used to compare the two in the experiments. */
#define USE_SCHED_FIFO  1

/* SCHED_FIFO priorities: 1 (lowest) .. 99 (highest). */
#define PRIO_SUPERVISOR 90      /* above everything: it must always react */
#define PRIO_PHYSICS    80
#define PRIO_COORD      75      /* gait coordinator */
#define PRIO_LEG        70      /* the 6 leg threads */
#define PRIO_ESTIMATOR  60
#define PRIO_LOAD       40      /* CPU load, normal */
#define PRIO_LOAD_HIGH  78      /* CPU load during fault L */
#define PRIO_MONITOR    10

/* CPU cores. The physics has a core of its own; every other RT thread
 * shares core 0, so that they really compete and priorities matter. */
#define RT_STACK_SIZE   (512 * 1024)   /* bytes, per RT thread */
#define CPU_PHYSICS     2
#define CPU_SHARED      0

#endif /* COMMON_H */
