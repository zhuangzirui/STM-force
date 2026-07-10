#include "kf_online.h"

/*
  This implementation keeps the NEW interface used by your current main.c,
  but uses the OLD Kalman filter logic internally:

  - Constant-acceleration model:
      theta_{k+1} = theta + omega*dt + 0.5*a*dt^2
      omega_{k+1} = omega + a*dt
      acc_{k+1}   = acc

  - Process noise matrix Q(dt) constructed as in the old code:
      q11 = dt^4/4 * q_proc, q12 = dt^3/2 * q_proc, q13 = dt^2/2 * q_proc, ...
      q22 = dt^2 * q_proc,   q23 = dt   * q_proc,   q33 = 1    * q_proc

  - Covariance update uses the old simplified form:
      P = P_pred - K * (row0 of P_pred)
    (NOT Joseph-stabilized form)

  - dt has only a small minimum clamp (same as the old code)

  SAFETY ADDITIONS (NEW):
  - Clamp omega inside KF state (in predict and update), so spikes don't propagate.
  - Optional innovation gating: if |angle_meas - theta_pred| is too large,
    treat it as a measurement glitch and skip update (predict-only for that step).
*/

/* ---------------------------- Safety limits --------------------------------
   Units: theta in deg, omega in deg/s (consistent with your kinematics2link usage).
   You can override these by defining them BEFORE including kf_online.h,
   or (if you don't want to touch headers) leave these defaults here.
---------------------------------------------------------------------------- */
#ifndef KF_LIMIT_OMEGA_ABS_MAX_DEG_S
#define KF_LIMIT_OMEGA_ABS_MAX_DEG_S   600.0
#endif

#ifndef KF_LIMIT_INNOV_ABS_MAX_DEG
#define KF_LIMIT_INNOV_ABS_MAX_DEG     180.0
#endif

#ifndef KF_LIMIT_ENABLE_INNOV_GATING
#define KF_LIMIT_ENABLE_INNOV_GATING   1
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Small helpers (avoid extra headers) */
static inline double clamp_d(double x, double lo, double hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}
static inline double abs_d(double x) {
    return (x < 0.0) ? -x : x;
}

void kf_init(KFState* s,
             double theta0,
             double omega0,
             double acc0,
             double s_theta0,
             double s_omega0,
             double s_acc0,
             double t0)
{
    int i, j;

    s->x[0] = theta0;
    s->x[1] = clamp_d(omega0,
                      -KF_LIMIT_OMEGA_ABS_MAX_DEG_S,
                       KF_LIMIT_OMEGA_ABS_MAX_DEG_S);
    s->x[2] = acc0;

    /* Initialize P to diagonal */
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            s->P[i][j] = 0.0;
        }
    }
    s->P[0][0] = s_theta0;
    s->P[1][1] = s_omega0;
    s->P[2][2] = s_acc0;

    s->last_t = t0;
    s->inited = 1;
}

/* Prediction-only: x = A x, P = A P A^T + Q */
void kf_predict(KFState* s, double t_now, double q_proc, double tau, double inertia)
{
    if (!s->inited) return;

    double dt = t_now - s->last_t;
    if (dt < 1e-9) dt = 1e-9;
    s->last_t = t_now;

    double alpha_deg = (tau / inertia) * (180.0 / M_PI);

    /* State transition matrix A(dt) */
    double A[3][3] = {
        {1.0, dt, 0.5*dt*dt},
        {0.0, 1.0, dt},
        {0.0, 0.0, 1.0}
    };

    /* Process noise Q(dt) (old style) */
    double q11 = dt*dt*dt*dt/4.0 * q_proc;
    double q12 = dt*dt*dt/2.0   * q_proc;
    double q13 = dt*dt/2.0      * q_proc;
    double q22 = dt*dt          * q_proc;
    double q23 = dt             * q_proc;
    double q33 = 1.0            * q_proc;

    double Q[3][3] = {
        {q11, q12, q13},
        {q12, q22, q23},
        {q13, q23, q33}
    };

    /* x_pred = A * x */
    double xp[3] = {
        A[0][0]*s->x[0] + A[0][1]*s->x[1] + A[0][2]*s->x[2]+ (0.5 * dt * dt * alpha_deg),
        A[1][0]*s->x[0] + A[1][1]*s->x[1] + A[1][2]*s->x[2]+ (dt * alpha_deg),
        A[2][0]*s->x[0] + A[2][1]*s->x[1] + A[2][2]*s->x[2]
    };

    /* SAFETY: clamp omega in the predicted state (prevents propagation) */
    xp[1] = clamp_d(xp[1],
                    -KF_LIMIT_OMEGA_ABS_MAX_DEG_S,
                     KF_LIMIT_OMEGA_ABS_MAX_DEG_S);

    /* P_pred = A*P*A^T + Q */
    double Pp[3][3] = {{0}};
    double Pnew[3][3] = {{0}};
    int i, j, k;

    /* Pp = A * P */
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            double sum = 0.0;
            for (k = 0; k < 3; k++) {
                sum += A[i][k] * s->P[k][j];
            }
            Pp[i][j] = sum;
        }
    }

    /* Pnew = (A*P) * A^T + Q */
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            double sum = 0.0;
            for (k = 0; k < 3; k++) {
                /* A^T[k][j] == A[j][k] */
                sum += Pp[i][k] * A[j][k];
            }
            Pnew[i][j] = sum + Q[i][j];
        }
    }

    /* Store prediction back */
    s->x[0] = xp[0];
    s->x[1] = xp[1];
    s->x[2] = xp[2];

    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            s->P[i][j] = Pnew[i][j];
        }
    }
}

/* Predict + update: same old measurement update with y = theta + noise */
void kf_update(KFState* s,
               double t_now,
               double angle_meas,
               double R_var,
               double q_proc,
               double tau,
			   double inertia)
{
    if (!s->inited) return;

    /* 1) Predict first */
    kf_predict(s, t_now, q_proc, tau, inertia);

    /* 2) Innovation */
    double r = angle_meas - s->x[0];

#if KF_LIMIT_ENABLE_INNOV_GATING
    /*
      SAFETY: innovation gating
      If residual is absurdly large, likely encoder glitch / wrap issue.
      Skip measurement update to avoid injecting bad data into the filter.
      (We keep the predicted state; omega already clamped in predict.)
    */
    if (abs_d(r) > KF_LIMIT_INNOV_ABS_MAX_DEG) {
        /* extra safety: keep omega bounded (already done in predict, but safe) */
        s->x[1] = clamp_d(s->x[1],
                          -KF_LIMIT_OMEGA_ABS_MAX_DEG_S,
                           KF_LIMIT_OMEGA_ABS_MAX_DEG_S);
        return;
    }
#endif

    double S = s->P[0][0] + R_var;
    if (S < 1e-12) S = 1e-12;

    /* K = first column of P / S (H = [1 0 0]) */
    double K[3] = {
        s->P[0][0] / S,
        s->P[1][0] / S,
        s->P[2][0] / S
    };

    /* 3) State update */
    s->x[0] = s->x[0] + K[0] * r;
    s->x[1] = s->x[1] + K[1] * r;
    s->x[2] = s->x[2] + K[2] * r;

    /* SAFETY: clamp omega after update as well */
    s->x[1] = clamp_d(s->x[1],
                      -KF_LIMIT_OMEGA_ABS_MAX_DEG_S,
                       KF_LIMIT_OMEGA_ABS_MAX_DEG_S);

    /*
      4) Covariance update (old simplified form):
         P = P_pred - K * (row0 of P_pred)
    */
    {
        double row0[3] = { s->P[0][0], s->P[0][1], s->P[0][2] };
        int i, j;
        for (i = 0; i < 3; i++) {
            for (j = 0; j < 3; j++) {
                s->P[i][j] = s->P[i][j] - K[i] * row0[j];
            }
        }
    }
}

double kf_theta(const KFState* s) { return s->x[0]; }
double kf_omega(const KFState* s) { return s->x[1]; }
double kf_acc  (const KFState* s) { return s->x[2]; }

#include <string.h>

void kf_system_init(KFSystem *sys) {
    memset(sys, 0, sizeof(KFSystem));
    sys->is_inited = 0;

    /*  Initialize velocity filter to zero */
    sys->filter_vel_upper = 0.0;
    sys->filter_vel_lower = 0.0;
}

void kf_system_update(KFSystem *sys,
                      double t_now,
                      int stable_flag,
                      double raw_upper_deg,
                      double raw_lower_deg,
                      double R_var,
                      double Q_acc,
                      double tau_u, double tau_l,
					  double inertia,
                      double *out_upper_deg, double *out_lower_deg,
                      double *out_upper_vel, double *out_lower_vel)
{
    if (!sys->is_inited) {
    	/* Initialize KF with current raw angles to prevent startup jumps */
        kf_init(&sys->upper, raw_upper_deg, 0.0, 0.0, 5.0, 500.0, 2000.0, t_now);
        kf_init(&sys->lower, raw_lower_deg, 0.0, 0.0, 5.0, 500.0, 2000.0, t_now);
        sys->is_inited = 1;

        /* Initialize filter velocity */
        sys->filter_vel_upper = 0.0;
        sys->filter_vel_lower = 0.0;
    }
    
    else {
    	if (stable_flag) {
    		/* [Case A] Signal Stable: Standard KF Update
			 * Perform standard Predict + Correct cycle using real measurements.
			 * This keeps the covariance matrix P small and confident.
			 */
			kf_update(&sys->upper, t_now, raw_upper_deg, R_var, Q_acc, tau_u, inertia);
			kf_update(&sys->lower, t_now, raw_lower_deg, R_var, Q_acc, tau_l, inertia);
		}
		else {
			/* [Case B] Signal Unstable: Prediction & Covariance Clamping
			 * The sensor data is unreliable. We rely on the internal physics model.
			 */

			/* Step 1: Inertial Prediction (Predict Only)
			 * Propagate the state forward based on velocity and acceleration.
			 * Side Effect: The uncertainty (P matrix) will grow with time.
			 */
			kf_predict(&sys->upper, t_now, Q_acc, tau_u, inertia);
			kf_predict(&sys->lower, t_now, Q_acc, tau_l, inertia);
			/* Step 2: Covariance Clamping (P-Matrix Protection)
			 * If uncertainty (P) grows too large (blind for too long),
			 * perform a "Pseudo-Measurement Update" to stabilize the filter.
			 * Threshold: 50x the measurement noise variance.
			 */
			double p_limit = R_var * 50.0;
			/* Execute Fake Update:
			 * Use the CURRENT predicted state (x[0]) as the measurement.
			 * - Residual = 0 (No position jump/snap).
			 * - Effect: P matrix shrinks, preventing violent corrections when signal returns.
			 */
			if (sys->upper.P[0][0] > p_limit) {
				kf_update(&sys->upper, t_now, sys->upper.x[0], R_var, Q_acc, tau_u, inertia);
			}
			if (sys->lower.P[0][0] > p_limit) {
				kf_update(&sys->lower, t_now, sys->lower.x[0], R_var, Q_acc, tau_l, inertia);
			}
		}
    }

        /* 3. Get Raw KF Outputs */
        double kf_pos_u = kf_theta(&sys->upper);
        double kf_pos_l = kf_theta(&sys->lower);

        double raw_kf_vel_u = kf_omega(&sys->upper);
        double raw_kf_vel_l = kf_omega(&sys->lower);

        /* -----------------------------------------------------------
        [CRITICAL OPTIMIZATION] Velocity Low-Pass Filter (LPF)
        Formula: Output = alpha * New + (1-alpha) * Old
        Purpose: Remove high-frequency spikes caused by low R_var
        ----------------------------------------------------------- */
        sys->filter_vel_upper = KF_VEL_LPF_ALPHA * raw_kf_vel_u +
                               (1.0 - KF_VEL_LPF_ALPHA) * sys->filter_vel_upper;

        sys->filter_vel_lower = KF_VEL_LPF_ALPHA * raw_kf_vel_l +
                               (1.0 - KF_VEL_LPF_ALPHA) * sys->filter_vel_lower;

        /* 4. Output Results */
        /* Position: Use raw KF value  */
        if (out_upper_deg) *out_upper_deg = kf_pos_u;
        if (out_lower_deg) *out_lower_deg = kf_pos_l;

        /* Velocity: Use LPF smoothed value   */
//        if (out_upper_vel) *out_upper_vel = sys->filter_vel_upper;
//        if (out_lower_vel) *out_lower_vel = sys->filter_vel_lower;
        if (out_upper_vel) *out_upper_vel = raw_kf_vel_u;
		if (out_lower_vel) *out_lower_vel = raw_kf_vel_l;
}
