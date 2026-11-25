/*
 * kinematics.h - Leg kinematics of the hexapod. Pure math: no threads,
 * no MuJoCo, so it can be unit-tested on its own (tests/test_kinematics.c).
 *
 * Frames (see the header of hexapod.xml):
 *   body frame: x forward, y left, z up, origin at the body center.
 *   leg frame:  origin at the hip of leg i, x radial outward, z up;
 *               it is the body frame rotated by alpha_i = i * 60 deg about z.
 * Joint angles q[3] = {coxa, femur, tibia}, same signs as the MJCF joints.
 */
#ifndef KINEMATICS_H
#define KINEMATICS_H

typedef struct {
    double x, y, z;
} vec3_t;

/* Return codes of leg_ik(). */
#define KIN_OK              0
#define KIN_UNREACHABLE   (-1)   /* point outside the leg workspace */
#define KIN_OUT_OF_RANGE  (-2)   /* reachable, but a joint limit is violated */

/* Joint limits used by leg_ik(), indexed by JOINT_COXA/FEMUR/TIBIA. */
extern const double kin_joint_min[3];
extern const double kin_joint_max[3];

/* Mounting angle alpha_i of leg i (rad). */
double leg_mount_angle(int leg);

/* Point expressed in the body frame -> same point in the frame of leg i. */
vec3_t body_to_leg(int leg, vec3_t p_body);

/* Point expressed in the frame of leg i -> same point in the body frame. */
vec3_t leg_to_body(int leg, vec3_t p_leg);

/* Forward kinematics: joint angles -> foot position in the leg frame. */
vec3_t leg_fk(const double q[3]);

/* Inverse kinematics: foot position in the leg frame -> joint angles
 * (knee-up solution). On any error (KIN_UNREACHABLE, KIN_OUT_OF_RANGE)
 * q is left unchanged, so the caller keeps commanding the last valid
 * angles. Without the range check MuJoCo would silently clamp the servo
 * target (ctrlrange) and the foot would end up in a wrong place. */
int leg_ik(vec3_t p_leg, double q[3]);

#endif /* KINEMATICS_H */
