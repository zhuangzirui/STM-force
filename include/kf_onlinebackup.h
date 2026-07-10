#ifndef KF_ONLINE_BACKUP_H
#define KF_ONLINE_BACKUP_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Independent structure definition for the backup Kalman Filter state.
 * Suffix '_B' ensures no namespace collision with the primary KFState.
 */
typedef struct {
    double x[3];        /* State vector: [theta, omega, acc] */
    double P[3][3];     /* Covariance matrix */
    double last_t;      /* Timestamp of the last update */
    int inited;         /* Initialization flag */
} KFState_B;

/*
 * Independent structure for the backup dual-joint system.
 */
typedef struct {
    KFState_B upper;
    KFState_B lower;
    int is_inited;

    /* Internal states for velocity low-pass filtering */
    double filter_vel_upper;
    double filter_vel_lower;
} KFSystem_B;

/* ----------------------------------------------------------------
 * Kinematics-based Kalman Filter API (Backup Implementation)
 * ---------------------------------------------------------------- */

void kf_init_kinematics(KFState_B* s,
                        double theta0, double omega0, double acc0,
                        double s_theta0, double s_omega0, double s_acc0,
                        double t0);

void kf_predict_kinematics(KFState_B* s, double t_now, double q_proc);

void kf_update_kinematics(KFState_B* s, double t_now, double angle_meas,
                          double R_var, double q_proc);

void kf_system_update_kinematics(KFSystem_B *sys,
                                 double t_now,
                                 int stable_flag,
                                 double raw_upper_deg,
                                 double raw_lower_deg,
                                 double R_var,
                                 double Q_acc,
                                 double *out_upper_deg, double *out_lower_deg,
                                 double *out_upper_vel, double *out_lower_vel);

#ifdef __cplusplus
}
#endif

#endif /* KF_ONLINE_BACKUP_H */
