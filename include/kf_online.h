#ifndef KF_ONLINE_H
#define KF_ONLINE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Default parameters used by the new main code (adjust if needed) */
#ifndef KF_DEFAULT_R_VAR
#define KF_DEFAULT_R_VAR   1e-8
#endif

#ifndef KF_DEFAULT_Q_ACC
#define KF_DEFAULT_Q_ACC   0.1
#endif

/* ----------------------------------------------------------------
 * [Parameter Tuning Section]
 * ----------------------------------------------------------------
 * KF_VEL_LPF_ALPHA: Velocity Low-Pass Filter Coefficient (0.0 ~ 1.0)
 * - 1.0 : No filtering (Passthrough KF raw output, noisy)
 * - 0.1 : Strong filtering (Very smooth, but higher latency)
 * - Recommended: 0.15 ~ 0.25 (Balance between smoothness and response)
 * ---------------------------------------------------------------- */
#ifndef KF_VEL_LPF_ALPHA
#define KF_VEL_LPF_ALPHA  0.005
#endif

/* ---------------------------- KF safety limits -----------------------------
 * Units:
 *   theta in deg, omega in deg/s (consistent with your kinematics2link usage).
 * Override these by defining them BEFORE including kf_online.h if needed.
 * -------------------------------------------------------------------------- */
#ifndef KF_LIMIT_OMEGA_ABS_MAX_DEG_S
#define KF_LIMIT_OMEGA_ABS_MAX_DEG_S   1200.0
#endif

/* Innovation gate (abs(angle_meas - theta_pred)) threshold in deg.
   If exceeded, treat measurement as a glitch and skip update. */
#ifndef KF_LIMIT_INNOV_ABS_MAX_DEG
#define KF_LIMIT_INNOV_ABS_MAX_DEG     180.0
#endif

/* 1: enable innovation gating; 0: disable */
#ifndef KF_LIMIT_ENABLE_INNOV_GATING
#define KF_LIMIT_ENABLE_INNOV_GATING   1
#endif


typedef struct {
    double x[3];        /* state: [theta, omega, acc] */
    double P[3][3];     /* covariance */
    double last_t;      /* last update time (seconds) */
    int inited;         /* nonzero once initialized */
} KFState;

/* Initialize filter state and covariance */
void kf_init(KFState* s,
             double theta0,
             double omega0,
             double acc0,
             double s_theta0,
             double s_omega0,
             double s_acc0,
             double t0);

/* Prediction-only step (use when measurements are unstable) */
void kf_predict(KFState* s,
                double t_now,
                double q_proc,
                double tau,
                double inertia);

/* Predict + measurement update step (use when measurement is stable) */
void kf_update(KFState* s,
               double t_now,
               double angle_meas,
               double R_var,
               double q_proc,
               double tau,
			   double inertia);

/* Accessors (match the new main's expectations) */
double kf_theta(const KFState* s);
double kf_omega(const KFState* s);
double kf_acc  (const KFState* s);

typedef struct {
    KFState upper;
    KFState lower;
    int is_inited;

    /*  Memory variables for Velocity Low-Pass Filter */
    double filter_vel_upper;
    double filter_vel_lower;

} KFSystem;


void kf_system_init(KFSystem *sys);

void kf_system_update(KFSystem *sys,
                      double t_now,
                      int stable_flag,
                      double raw_upper_deg,
                      double raw_lower_deg,
                      double R_var,
                      double Q_acc,
                      double tau_u, double tau_l, double inertia,
                      double *out_upper_deg, double *out_lower_deg,
                      double *out_upper_vel, double *out_lower_vel);
#ifdef __cplusplus
}
#endif

#endif /* KF_ONLINE_H */
