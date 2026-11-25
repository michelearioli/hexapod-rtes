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

#endif /* COMMON_H */
