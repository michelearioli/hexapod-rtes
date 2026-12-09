/* kinematics.c - Leg FK/IK and body <-> leg frames.
 * Femur angle > 0 = up, tibia angle > 0 = knee bent down. */
#include "kinematics.h"

#include <math.h>

#include "common.h"

const double kin_joint_min[3] = { COXA_MIN, FEMUR_MIN, TIBIA_MIN };
const double kin_joint_max[3] = { COXA_MAX, FEMUR_MAX, TIBIA_MAX };

double leg_mount_angle(int leg)
{
    return leg * (2.0 * M_PI / NUM_LEGS);
}

vec3_t body_to_leg(int leg, vec3_t p)
{
    double a = leg_mount_angle(leg);
    double c = cos(a), s = sin(a);

    double dx = p.x - BODY_RADIUS * c;
    double dy = p.y - BODY_RADIUS * s;

    return (vec3_t){ c * dx + s * dy, -s * dx + c * dy, p.z };
}

vec3_t leg_to_body(int leg, vec3_t p)
{
    double a = leg_mount_angle(leg);
    double c = cos(a), s = sin(a);

    return (vec3_t){ c * p.x - s * p.y + BODY_RADIUS * c,
                     s * p.x + c * p.y + BODY_RADIUS * s,
                     p.z };
}

vec3_t leg_fk(const double q[3])
{
    double t1 = q[JOINT_COXA], t2 = q[JOINT_FEMUR], t3 = q[JOINT_TIBIA];

    double rho = L_COXA + L_FEMUR * cos(t2) + L_TIBIA * cos(t2 - t3);
    double z   =          L_FEMUR * sin(t2) + L_TIBIA * sin(t2 - t3);

    return (vec3_t){ rho * cos(t1), rho * sin(t1), z };
}

/* Rounding can push a valid argument just outside [-1, 1]: acos would give NaN. */
static double safe_acos(double v)
{
    if (v > 1.0)  v = 1.0;
    if (v < -1.0) v = -1.0;
    return acos(v);
}

int leg_ik(vec3_t p, double q[3])
{
    const double L2 = L_FEMUR, L3 = L_TIBIA;

    double t1 = atan2(p.y, p.x);
    double r  = hypot(p.x, p.y) - L_COXA;
    double d  = hypot(r, p.z);                  /* femur joint -> foot */

    if (d > L2 + L3 || d < fabs(L2 - L3) || d < 1e-9)
        return KIN_UNREACHABLE;

    /* law of cosines */
    double alpha = safe_acos((L2 * L2 + d * d - L3 * L3) / (2.0 * L2 * d));
    double knee  = safe_acos((L2 * L2 + L3 * L3 - d * d) / (2.0 * L2 * L3));

    double sol[3];
    sol[JOINT_COXA]  = t1;
    sol[JOINT_FEMUR] = atan2(p.z, r) + alpha;
    sol[JOINT_TIBIA] = M_PI - knee;

    for (int j = 0; j < 3; j++)
        if (sol[j] < kin_joint_min[j] || sol[j] > kin_joint_max[j])
            return KIN_OUT_OF_RANGE;
    for (int j = 0; j < 3; j++)
        q[j] = sol[j];
    return KIN_OK;
}
