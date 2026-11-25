/*
 * kinematics.c - Leg forward/inverse kinematics and body <-> leg transforms.
 *
 * Leg geometry in the vertical plane that contains the leg (after the coxa
 * rotation), with r = horizontal distance from the femur joint:
 *
 *        femur joint     knee
 *            o-----L2-----o            theta2: femur pitch, > 0 = up
 *           /              \           theta3: knee bend,  > 0 = down,
 *   coxa --o                L3                 0 = tibia aligned with femur
 *     L1                     \         tibia pitch = theta2 - theta3
 *                             o foot
 */
#include "kinematics.h"

#include <math.h>

#include "common.h"

const double kin_joint_min[3] = { COXA_MIN, FEMUR_MIN, TIBIA_MIN };
const double kin_joint_max[3] = { COXA_MAX, FEMUR_MAX, TIBIA_MAX };

double leg_mount_angle(int leg)
{
    return leg * (2.0 * M_PI / NUM_LEGS);   /* i * 60 deg */
}

vec3_t body_to_leg(int leg, vec3_t p)
{
    double a = leg_mount_angle(leg);
    double c = cos(a), s = sin(a);

    /* 1. translate: position relative to the hip */
    double dx = p.x - BODY_RADIUS * c;
    double dy = p.y - BODY_RADIUS * s;

    /* 2. rotate by -alpha about z: R(-a) = [c s; -s c] */
    return (vec3_t){ c * dx + s * dy, -s * dx + c * dy, p.z };
}

vec3_t leg_to_body(int leg, vec3_t p)
{
    double a = leg_mount_angle(leg);
    double c = cos(a), s = sin(a);

    /* inverse of body_to_leg: rotate by +alpha, then translate */
    return (vec3_t){ c * p.x - s * p.y + BODY_RADIUS * c,
                     s * p.x + c * p.y + BODY_RADIUS * s,
                     p.z };
}

vec3_t leg_fk(const double q[3])
{
    double t1 = q[JOINT_COXA], t2 = q[JOINT_FEMUR], t3 = q[JOINT_TIBIA];

    /* in the leg plane: horizontal reach from the hip and height */
    double rho = L_COXA + L_FEMUR * cos(t2) + L_TIBIA * cos(t2 - t3);
    double z   =          L_FEMUR * sin(t2) + L_TIBIA * sin(t2 - t3);

    /* the coxa rotates the leg plane about z */
    return (vec3_t){ rho * cos(t1), rho * sin(t1), z };
}

/* acos with the argument clamped to [-1, 1]: rounding can push a valid
 * value slightly outside the domain and acos would return NaN. */
static double safe_acos(double v)
{
    if (v > 1.0)  v = 1.0;
    if (v < -1.0) v = -1.0;
    return acos(v);
}

int leg_ik(vec3_t p, double q[3])
{
    const double L2 = L_FEMUR, L3 = L_TIBIA;

    double t1 = atan2(p.y, p.x);                /* coxa: aim the leg plane */
    double r  = hypot(p.x, p.y) - L_COXA;       /* reach from femur joint */
    double d  = hypot(r, p.z);                  /* femur joint -> foot */

    /* Triangle femur-tibia exists only if |L2 - L3| <= d <= L2 + L3. */
    if (d > L2 + L3 || d < fabs(L2 - L3) || d < 1e-9)
        return KIN_UNREACHABLE;

    /* Law of cosines: angle at the femur joint between the line to the
     * foot and the femur; angle at the knee between femur and tibia. */
    double alpha = safe_acos((L2 * L2 + d * d - L3 * L3) / (2.0 * L2 * d));
    double knee  = safe_acos((L2 * L2 + L3 * L3 - d * d) / (2.0 * L2 * L3));

    double sol[3];
    sol[JOINT_COXA]  = t1;
    sol[JOINT_FEMUR] = atan2(p.z, r) + alpha;   /* knee-up solution */
    sol[JOINT_TIBIA] = M_PI - knee;             /* bend from straight */

    /* Reject solutions outside the joint limits; write q only if valid. */
    for (int j = 0; j < 3; j++)
        if (sol[j] < kin_joint_min[j] || sol[j] > kin_joint_max[j])
            return KIN_OUT_OF_RANGE;
    for (int j = 0; j < 3; j++)
        q[j] = sol[j];
    return KIN_OK;
}
