/* kinematics.h - Leg kinematics, pure math. Leg frame = body frame rotated
 * by i*60 deg about z, origin at the hip. */
#ifndef KINEMATICS_H
#define KINEMATICS_H

typedef struct {
    double x, y, z;
} vec3_t;

#define KIN_OK              0
#define KIN_UNREACHABLE   (-1)
#define KIN_OUT_OF_RANGE  (-2)

extern const double kin_joint_min[3];
extern const double kin_joint_max[3];

double leg_mount_angle(int leg);
vec3_t body_to_leg(int leg, vec3_t p_body);
vec3_t leg_to_body(int leg, vec3_t p_leg);
vec3_t leg_fk(const double q[3]);

/* Knee-up solution. On error q is unchanged: MuJoCo would silently clamp an
 * out-of-range target and put the foot in the wrong place. */
int leg_ik(vec3_t p_leg, double q[3]);

#endif /* KINEMATICS_H */
