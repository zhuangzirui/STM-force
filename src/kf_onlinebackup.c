#include "kf_onlinebackup.h"
#include <string.h>

/* Constants for kinematics-based safety limits */
#define KF_LIMIT_OMEGA_ABS_MAX_KIN   1200.0
#define KF_LIMIT_INNOV_ABS_MAX_KIN   180.0
#define KF_LIMIT_ENABLE_INNOV_KIN    1
#define KF_VEL_LPF_ALPHA             0.005

static inline double clamp_d_kin(double x, double lo, double hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}
static inline double abs_d_kin(double x) {
    return (x < 0.0) ? -x : x;
}

void kf_init_kinematics(KFState_B* s, double theta0, double omega0, double acc0,
                        double s_theta0, double s_omega0, double s_acc0, double t0)
{
    int i, j;
    s->x[0] = theta0;
    s->x[1] = clamp_d_kin(omega0, -KF_LIMIT_OMEGA_ABS_MAX_KIN, KF_LIMIT_OMEGA_ABS_MAX_KIN);
    s->x[2] = acc0;

    for (i = 0; i < 3; i++) for (j = 0; j < 3; j++) s->P[i][j] = 0.0;
    s->P[0][0] = s_theta0; s->P[1][1] = s_omega0; s->P[2][2] = s_acc0;

    s->last_t = t0;
    s->inited = 1;
}

void kf_predict_kinematics(KFState_B* s, double t_now, double q_proc)
{
    if (!s->inited) return;

    double dt = t_now - s->last_t;
    if (dt < 1e-9) dt = 1e-9;
    s->last_t = t_now;

    /* A Matrix: Constant acceleration model without force input */
    double A[3][3] = {
        {1.0, dt, 0.5*dt*dt},
        {0.0, 1.0, dt},
        {0.0, 0.0, 1.0}
    };

    /* Process noise covariance Q */
    double q11 = dt*dt*dt*dt/4.0 * q_proc;
    double q12 = dt*dt*dt/2.0   * q_proc;
    double q13 = dt*dt/2.0      * q_proc;
    double q22 = dt*dt          * q_proc;
    double q23 = dt             * q_proc;
    double q33 = 1.0            * q_proc;

    double Q[3][3] = { {q11, q12, q13}, {q12, q22, q23}, {q13, q23, q33} };

    /* State prediction: x_pred = A * x */
    double xp[3] = {
        A[0][0]*s->x[0] + A[0][1]*s->x[1] + A[0][2]*s->x[2],
        A[1][0]*s->x[0] + A[1][1]*s->x[1] + A[1][2]*s->x[2],
        A[2][0]*s->x[0] + A[2][1]*s->x[1] + A[2][2]*s->x[2]
    };

    xp[1] = clamp_d_kin(xp[1], -KF_LIMIT_OMEGA_ABS_MAX_KIN, KF_LIMIT_OMEGA_ABS_MAX_KIN);

    /* Covariance prediction: P_pred = A * P * A^T + Q */
    double Pp[3][3] = {{0}};
    double Pnew[3][3] = {{0}};
    int i, j, k;

    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            double sum = 0.0;
            for (k = 0; k < 3; k++) sum += A[i][k] * s->P[k][j];
            Pp[i][j] = sum;
        }
    }
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            double sum = 0.0;
            for (k = 0; k < 3; k++) sum += Pp[i][k] * A[j][k];
            Pnew[i][j] = sum + Q[i][j];
        }
    }

    s->x[0] = xp[0]; s->x[1] = xp[1]; s->x[2] = xp[2];
    for (i = 0; i < 3; i++) for (j = 0; j < 3; j++) s->P[i][j] = Pnew[i][j];
}

void kf_update_kinematics(KFState_B* s, double t_now, double angle_meas, double R_var, double q_proc)
{
    if (!s->inited) return;

    /* Prediction step */
    kf_predict_kinematics(s, t_now, q_proc);

    double r = angle_meas - s->x[0];

#if KF_LIMIT_ENABLE_INNOV_KIN
    if (abs_d_kin(r) > KF_LIMIT_INNOV_ABS_MAX_KIN) {
        s->x[1] = clamp_d_kin(s->x[1], -KF_LIMIT_OMEGA_ABS_MAX_KIN, KF_LIMIT_OMEGA_ABS_MAX_KIN);
        return;
    }
#endif

    /* Kalman Gain Calculation */
    double S = s->P[0][0] + R_var;
    if (S < 1e-12) S = 1e-12;

    double K[3] = { s->P[0][0] / S, s->P[1][0] / S, s->P[2][0] / S };

    /* State Update */
    s->x[0] += K[0] * r;
    s->x[1] += K[1] * r;
    s->x[2] += K[2] * r;

    s->x[1] = clamp_d_kin(s->x[1], -KF_LIMIT_OMEGA_ABS_MAX_KIN, KF_LIMIT_OMEGA_ABS_MAX_KIN);

    /* Covariance Update */
    double row0[3] = { s->P[0][0], s->P[0][1], s->P[0][2] };
    int i, j;
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) s->P[i][j] -= K[i] * row0[j];
    }
}

void kf_system_update_kinematics(KFSystem_B *sys,
                                 double t_now,
                                 int stable_flag,
                                 double raw_upper_deg,
                                 double raw_lower_deg,
                                 double R_var,
                                 double Q_acc,
                                 double *out_upper_deg, double *out_lower_deg,
                                 double *out_upper_vel, double *out_lower_vel)
{
    if (!sys->is_inited) {
        /* Initialize backup filters */
        kf_init_kinematics(&sys->upper, raw_upper_deg, 0.0, 0.0, 5.0, 500.0, 2000.0, t_now);
        kf_init_kinematics(&sys->lower, raw_lower_deg, 0.0, 0.0, 5.0, 500.0, 2000.0, t_now);
        sys->is_inited = 1;
        sys->filter_vel_upper = 0.0;
        sys->filter_vel_lower = 0.0;
    }
    else {
        if (stable_flag) {
            /* Case A: Signal Stable - Full Update */
            kf_update_kinematics(&sys->upper, t_now, raw_upper_deg, R_var, Q_acc);
            kf_update_kinematics(&sys->lower, t_now, raw_lower_deg, R_var, Q_acc);
        }
        else {
            /* Case B: Signal Unstable - Predict Only */
            kf_predict_kinematics(&sys->upper, t_now, Q_acc);
            kf_predict_kinematics(&sys->lower, t_now, Q_acc);

            /* Prevent covariance explosion during extended signal loss */
            double p_limit = R_var * 50.0;
            if (sys->upper.P[0][0] > p_limit) {
                kf_update_kinematics(&sys->upper, t_now, sys->upper.x[0], R_var, Q_acc);
            }
            if (sys->lower.P[0][0] > p_limit) {
                kf_update_kinematics(&sys->lower, t_now, sys->lower.x[0], R_var, Q_acc);
            }
        }
    }

    double raw_kf_vel_u = sys->upper.x[1];
    double raw_kf_vel_l = sys->lower.x[1];

    /* Apply Low-Pass Filter to velocity estimates */
    sys->filter_vel_upper = KF_VEL_LPF_ALPHA * raw_kf_vel_u + (1.0 - KF_VEL_LPF_ALPHA) * sys->filter_vel_upper;
    sys->filter_vel_lower = KF_VEL_LPF_ALPHA * raw_kf_vel_l + (1.0 - KF_VEL_LPF_ALPHA) * sys->filter_vel_lower;

    if (out_upper_deg) *out_upper_deg = sys->upper.x[0];
    if (out_lower_deg) *out_lower_deg = sys->lower.x[0];
    if (out_upper_vel) *out_upper_vel = raw_kf_vel_u;
    if (out_lower_vel) *out_lower_vel = raw_kf_vel_l;
}
