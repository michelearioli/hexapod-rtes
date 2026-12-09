/* common.h - All parameters: geometry (must match hexapod.xml), rates,
 * priorities, thresholds. */
#ifndef COMMON_H
#define COMMON_H

/* ---- Robot geometry (m, rad) ---- */
#define NUM_LEGS        6
#define JOINTS_PER_LEG  3
#define NUM_JOINTS      (NUM_LEGS * JOINTS_PER_LEG)

#define BODY_RADIUS     0.10    /* body center -> hip */
#define L_COXA          0.05
#define L_FEMUR         0.08
#define L_TIBIA         0.12

/* ctrl index of a joint = JOINTS_PER_LEG * leg + j */
enum { JOINT_COXA = 0, JOINT_FEMUR = 1, JOINT_TIBIA = 2 };

/* Same as the MJCF joint ranges (checked by tests/test_model.c). */
#define COXA_MIN   (-0.785)
#define COXA_MAX     0.785
#define FEMUR_MIN  (-1.0)
#define FEMUR_MAX    1.57
#define TIBIA_MIN    0.0
#define TIBIA_MAX    2.6

/* ---- Gait ---- */
#define STAND_REACH     0.15    /* neutral foot, leg frame x */
#define STAND_HEIGHT    0.10    /* hip above the foot */
#define STEP_HEIGHT     0.03
#define GAIT_PERIOD     1.0     /* s */
#define SIT_HEIGHT      0.01    /* torso plate 1 cm above the ground */
#define HEIGHT_RATE     0.05    /* sit / stand speed (m/s) */

/* tests/test_gait.c: any command within these stays in the joint limits. */
#define VX_MAX          0.15
#define VY_MAX          0.10
#define WZ_MAX          0.80
#define ACC_LIN_MAX     0.30
#define ACC_ANG_MAX     1.60

/* ---- Rates (Hz) ---- */
#define PHYSICS_HZ      1000    /* = 1 / MJCF timestep */
#define CONTROL_HZ      100
#define ESTIMATOR_HZ    200
#define SUPERVISOR_HZ   50
#define MONITOR_HZ      5
#define LOAD_HZ         50
#define NSEC_PER_SEC    1000000000L

/* ---- Battery: drain/s = IDLE + TORQUE * sum|tau| (~13 min, ~25 s with B) ---- */
#define BATTERY_DRAIN_IDLE    0.0005
#define BATTERY_DRAIN_TORQUE  0.0002
#define BATTERY_FAST_FACTOR   30.0
#define BATTERY_LOW           0.30
#define BATTERY_CRITICAL      0.10
#define SEATED_TOL            0.01
#define SPEED_SCALE_DEGRADED  0.5

/* ---- CPU overload (fault L) ---- */
#define LOAD_BUSY_NS      (14 * 1000000L)  /* CPU time per 20 ms period */
#define OVERLOAD_CYCLES   5     /* supervisor cycles in a row with new misses */
#define OVERLOAD_CLEAR    1.0   /* s without misses */

/* ---- Broken leg: a healthy servo tracks within ~0.02 rad ---- */
#define LEG_ERR_MAX       0.30
#define LEG_ERR_CYCLES    5
#define LEG_GRACE         1.0   /* s after start/reset: servos still settling */

/* ---- Scheduling and experiments ---- */
#define USE_SCHED_FIFO  1       /* 0: SCHED_OTHER, for comparison */

/* The hold must exceed two ~5 ms gaps left by the load, or without PI the
 * monitor would finish before the next load burst. */
#define USE_PRIORITY_INHERITANCE 1
#define MONITOR_HOLD_NS          (12 * 1000000L)

#define PRIO_SUPERVISOR 90
#define PRIO_PHYSICS    80
#define PRIO_GAIT       75
#define PRIO_ESTIMATOR  60
#define PRIO_LOAD       40
#define PRIO_LOAD_HIGH  78      /* fault L: above the gait controller only */
#define PRIO_MONITOR    10

#define RT_STACK_SIZE   (512 * 1024)   /* default 8 MB, all locked by mlockall */
#define CPU_PHYSICS     2
#define CPU_SHARED      0       /* every other thread competes here */

#endif /* COMMON_H */
