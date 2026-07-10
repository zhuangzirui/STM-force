/*
 * AIO force-test entry point.
 *
 * This ports the behavior of the older mainAIO.c into the current project
 * layout: current hardware wrappers, current KF API, current config.txt, and
 * the same 23-column data log used by the Python analyzer.
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

#ifndef MyRio_1900
#define MyRio_1900
#endif

#ifndef MyRio1900
#define MyRio1900
#endif

#include "MyRio.h"
#include "app_config.h"
#include "kf_online.h"
#include "kinematics2link.h"
#include "myRIO_aio.h"
#include "myRIO_dio.h"
#include "timing.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define AIO_LOG_PATH "data_collection_zhuang_AIO_xForce_test.txt"
#define AIO_VOLTAGE_LOG_PATH "data_collection_zhuang_AIO_voltage_sweep_test.txt"
#define AIO_MOUSE_TASK_TARGET_LOG_PATH "data_collection_zhuang_AIO_mouse_task_targets.csv"
#define AIO_LOOP_PERIOD_NS 500000ULL
#define AIO_FORCE_TEST_DRIVER_GAIN 10000.0
#define AIO_FORCE_TEST_LIMIT_N 4.0

enum {
    MOUSE_TASK_POINT = 0,
    MOUSE_TASK_ARC = 1,
    MOUSE_TASK_HOLD = 2
};

typedef struct {
    const char *name;
    int type;
    double start_x;
    double start_y;
    double end_x;
    double end_y;
    double force_dir_x;
    double force_dir_y;
    double center_x;
    double center_y;
    double radius_m;
    double start_angle_deg;
    double end_angle_deg;
    double hold_x;
    double hold_y;
    double hold_fx;
    double hold_fy;
} MouseTaskSpec;

static const MouseTaskSpec MOUSE_TASKS[] = {
    {"forward_reach_push", MOUSE_TASK_POINT,
     0.000, 0.035, 0.000, 0.055, 0.0, 1.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {"backward_pull", MOUSE_TASK_POINT,
     0.000, 0.055, 0.000, 0.035, 0.0, -1.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {"lateral_left_to_right", MOUSE_TASK_POINT,
     -0.012, 0.045, 0.012, 0.045, 1.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {"lateral_right_to_left", MOUSE_TASK_POINT,
     0.012, 0.045, -0.012, 0.045, -1.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {"diagonal_left_back_to_right_front", MOUSE_TASK_POINT,
     -0.010, 0.035, 0.010, 0.055, 0.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {"diagonal_right_back_to_left_front", MOUSE_TASK_POINT,
     0.010, 0.035, -0.010, 0.055, 0.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {"arc_left_to_right_front", MOUSE_TASK_ARC,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.000, 0.043, 0.012, -45.0, 45.0, 0.0, 0.0, 0.0, 0.0},
    {"arc_right_to_left_front", MOUSE_TASK_ARC,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.000, 0.043, 0.012, 45.0, -45.0, 0.0, 0.0, 0.0, 0.0},
    {"hold_center", MOUSE_TASK_HOLD,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.000, 0.040, 0.0, 0.0},
    {"hold_front", MOUSE_TASK_HOLD,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.000, 0.055, 0.0, 0.0},
    {"hold_back", MOUSE_TASK_HOLD,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.000, 0.030, 0.0, 0.0},
    {"hold_left", MOUSE_TASK_HOLD,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, -0.012, 0.045, 0.0, 0.0},
    {"hold_right", MOUSE_TASK_HOLD,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.012, 0.045, 0.0, 0.0}
};

enum {
    AIO_PHASE_PREP = 0,
    AIO_PHASE_RAMP = 1,
    AIO_PHASE_HOLD = 2,
    AIO_PHASE_ZERO = 3,
    AIO_PHASE_DONE = 4
};

static const char *aio_phase_name(int phase)
{
    switch (phase) {
    case AIO_PHASE_PREP: return "PREP";
    case AIO_PHASE_RAMP: return "RAMP";
    case AIO_PHASE_HOLD: return "HOLD";
    case AIO_PHASE_ZERO: return "ZERO";
    case AIO_PHASE_DONE: return "DONE";
    default: return "UNKNOWN";
    }
}

static const char *aio_test_mode_name(int mode)
{
    if (mode == AIO_TEST_MODE_MOUSE_TASK) {
        return "MOUSE_TASK";
    }
    if (mode == AIO_TEST_MODE_TORQUE_SEQUENCE) {
        return "TORQUE_SEQUENCE";
    }
    if (mode == AIO_TEST_MODE_VOLTAGE_SWEEP) {
        return "VOLTAGE_SWEEP";
    }
    return "FORCE_SEQUENCE";
}

static double clamp_double(double value, double lo, double hi)
{
    if (value > hi) return hi;
    if (value < lo) return lo;
    return value;
}

static double wrap_deg_180(double deg)
{
    while (deg > 180.0) deg -= 360.0;
    while (deg <= -180.0) deg += 360.0;
    return deg;
}

static void force_sensor_volts_to_force(double v0, double v1, double *fx, double *fy)
{
    const double DSA_OUTPUT_FULL_SCALE_V = 5.0;
    const double STRAIN_RANGE_X = 2000.0;
    const double STRAIN_RANGE_Y = 2000.0;

    double ex = (v0 / DSA_OUTPUT_FULL_SCALE_V) * STRAIN_RANGE_X;
    double ey = (v1 / DSA_OUTPUT_FULL_SCALE_V) * STRAIN_RANGE_Y;

    /* Remove factory initial imbalance before applying the force matrix. */
    ex -= sys_config.force_sensor_init_fx_strain_ue;
    ey -= sys_config.force_sensor_init_fy_strain_ue;

    *fx = 0.00709 * ex + (-0.00027) * ey;
    *fy = (-0.00017) * ex + 0.00651 * ey;
}

static void force_sensor_to_robot_frame(double sensor_fx, double sensor_fy,
                                        double upper_deg, double lower_deg,
                                        double *robot_fx, double *robot_fy,
                                        double *correction_angle_deg)
{
    /*
     * Rotate the zeroed sensor reaction force into the robot frame, then negate
     * it so the logged value has the same sign convention as the robot force
     * command applied to the endpoint:
     *
     *   correction = lower - 180
     *
     * A positive correction uses the standard counter-clockwise rotation
     * matrix. A negative correction rotates clockwise by abs(correction).
     *
     * IMPORTANT: rotate only the calibrated/corrected force vector, not raw
     * voltages. force_sensor_volts_to_force() has already converted v0/v1
     * through the sensor composition matrix, and baseline has already been
     * removed before this function is called.
     *
     *   [robot_fx]       [ cos(a) -sin(a) ] [sensor_fx]
     *   [robot_fy] = -1 *[ sin(a)  cos(a) ] [sensor_fy]
     */
    (void)upper_deg;
    *correction_angle_deg = lower_deg - 180.0;

    const double theta = (*correction_angle_deg) * M_PI / 180.0;
    const double c = cos(theta);
    const double s = sin(theta);

    *robot_fx = -(c * sensor_fx - s * sensor_fy);
    *robot_fy = -(s * sensor_fx + c * sensor_fy);
}

static void torques_to_volts(double upper_torque, double lower_torque,
                             double *upper_volt, double *lower_volt)
{
    double motor_factor = sys_config.motor_torque_constant *
                          sys_config.motor_gear_ratio;

    if (motor_factor < 0.00001) motor_factor = 1.0;

    double conversion_gain = sys_config.motor_driver_gain / motor_factor;

    *upper_volt = conversion_gain * upper_torque;
    *lower_volt = -conversion_gain * lower_torque;
}

static void torques_to_force(double upper_torque, double lower_torque,
                             double upper_deg, double lower_deg,
                             double link_m,
                             double *fx, double *fy)
{
    const double u = upper_deg * M_PI / 180.0;
    const double l = lower_deg * M_PI / 180.0;
    const double a = -sin(u) * link_m;
    const double b = cos(u) * link_m;
    const double c = -sin(l) * link_m;
    const double d = cos(l) * link_m;
    const double det = a * d - b * c;

    if (fabs(det) < 1e-9) {
        *fx = 0.0;
        *fy = 0.0;
        return;
    }

    *fx = (d * upper_torque - b * lower_torque) / det;
    *fy = (-c * upper_torque + a * lower_torque) / det;
}

static void force_to_torques_at_angles(double fx, double fy,
                                       double upper_deg, double lower_deg,
                                       double link_m,
                                       double *upper_torque,
                                       double *lower_torque)
{
    const double u = upper_deg * M_PI / 180.0;
    const double l = lower_deg * M_PI / 180.0;

    *upper_torque = fx * (-sin(u) * link_m) + fy * (cos(u) * link_m);
    *lower_torque = fx * (-sin(l) * link_m) + fy * (cos(l) * link_m);
}

static double minimum_jerk_profile(double r)
{
    r = clamp_double(r, 0.0, 1.0);
    return 10.0 * r * r * r -
           15.0 * r * r * r * r +
           6.0 * r * r * r * r * r;
}

static double minimum_jerk_derivative(double r)
{
    r = clamp_double(r, 0.0, 1.0);
    return 30.0 * r * r -
           60.0 * r * r * r +
           30.0 * r * r * r * r;
}

static void normalize_xy(double x, double y, double *nx, double *ny)
{
    double mag = sqrt(x * x + y * y);
    if (mag < 1e-12) {
        *nx = 0.0;
        *ny = 0.0;
        return;
    }
    *nx = x / mag;
    *ny = y / mag;
}

static void mouse_task_sample(const MouseTaskSpec *task,
                              double task_time_sec,
                              double duration_sec,
                              double *target_x,
                              double *target_y,
                              double *target_vx,
                              double *target_vy,
                              double *target_fx,
                              double *target_fy)
{
    double r;
    double s;
    double ds_dt;
    double fmag;
    double dir_x = 0.0;
    double dir_y = 0.0;

    if (duration_sec < 1e-9) {
        duration_sec = 1.0;
    }

    r = clamp_double(task_time_sec / duration_sec, 0.0, 1.0);
    s = minimum_jerk_profile(r);
    ds_dt = minimum_jerk_derivative(r) / duration_sec;

    if (task->type == MOUSE_TASK_ARC) {
        double start_rad = task->start_angle_deg * M_PI / 180.0;
        double end_rad = task->end_angle_deg * M_PI / 180.0;
        double theta = start_rad + s * (end_rad - start_rad);
        double theta_dot = ds_dt * (end_rad - start_rad);

        *target_x = task->center_x + task->radius_m * sin(theta);
        *target_y = task->center_y + task->radius_m * cos(theta);
        *target_vx = task->radius_m * cos(theta) * theta_dot;
        *target_vy = -task->radius_m * sin(theta) * theta_dot;
        normalize_xy(*target_vx, *target_vy, &dir_x, &dir_y);
    } else if (task->type == MOUSE_TASK_HOLD) {
        *target_x = task->hold_x;
        *target_y = task->hold_y;
        *target_vx = 0.0;
        *target_vy = 0.0;
        *target_fx = task->hold_fx;
        *target_fy = task->hold_fy + sys_config.aio_mouse_task_hold_force_n;
        return;
    } else {
        double dx = task->end_x - task->start_x;
        double dy = task->end_y - task->start_y;

        *target_x = task->start_x + s * dx;
        *target_y = task->start_y + s * dy;
        *target_vx = ds_dt * dx;
        *target_vy = ds_dt * dy;

        if (fabs(task->force_dir_x) > 1e-12 ||
            fabs(task->force_dir_y) > 1e-12) {
            normalize_xy(task->force_dir_x, task->force_dir_y, &dir_x, &dir_y);
        } else {
            normalize_xy(dx, dy, &dir_x, &dir_y);
        }
    }

    fmag = sys_config.aio_mouse_task_force_peak_n *
           sin(M_PI * r) * sin(M_PI * r);
    *target_fx = fmag * dir_x;
    *target_fy = fmag * dir_y;
}

static void limit_mouse_task_force_by_actual_torque(double actual_upper_deg,
                                                    double actual_lower_deg,
                                                    double *target_fx,
                                                    double *target_fy,
                                                    double *torque_upper_deg,
                                                    double *torque_lower_deg,
                                                    double *upper_torque,
                                                    double *lower_torque,
                                                    double *force_scale)
{
    double torque_mag;
    double limit_value;

    *torque_upper_deg = actual_upper_deg;
    *torque_lower_deg = actual_lower_deg;

    force_to_torques_at_angles(*target_fx, *target_fy,
                               *torque_upper_deg, *torque_lower_deg,
                               sys_config.link_length_m,
                               upper_torque, lower_torque);

    torque_mag = sqrt((*upper_torque) * (*upper_torque) +
                      (*lower_torque) * (*lower_torque));
    limit_value = fmax(fmax(fabs(*upper_torque), fabs(*lower_torque)),
                       torque_mag);
    *force_scale = 1.0;

    if (sys_config.aio_mouse_task_torque_limit_nm > 0.0 &&
        limit_value > sys_config.aio_mouse_task_torque_limit_nm) {
        *force_scale = sys_config.aio_mouse_task_torque_limit_nm / limit_value;
        *target_fx *= *force_scale;
        *target_fy *= *force_scale;
        *upper_torque *= *force_scale;
        *lower_torque *= *force_scale;
    }
}

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    NiFpga_Status status;
    myRIOAio aio;
    myRIODio dio;
    KFSystem kf_sys;
    int i;
    FILE *fptr = NULL;
    FILE *task_fptr = NULL;
    int is_voltage_sweep = 0;
    int is_torque_sequence = 0;
    int is_mouse_task = 0;
    const char *log_path = AIO_LOG_PATH;

    app_config_load("config.txt");

    is_voltage_sweep = (sys_config.aio_test_mode == AIO_TEST_MODE_VOLTAGE_SWEEP);
    is_torque_sequence = (sys_config.aio_test_mode == AIO_TEST_MODE_TORQUE_SEQUENCE);
    is_mouse_task = (sys_config.aio_test_mode == AIO_TEST_MODE_MOUSE_TASK);
    log_path = (sys_config.aio_test_mode == AIO_TEST_MODE_VOLTAGE_SWEEP) ?
               AIO_VOLTAGE_LOG_PATH : AIO_LOG_PATH;

    fptr = fopen(log_path, "w");
    if (fptr == NULL) {
        printf("Error opening %s\n", log_path);
        return 1;
    }

    if (is_mouse_task) {
        task_fptr = fopen(AIO_MOUSE_TASK_TARGET_LOG_PATH, "w");
        if (task_fptr == NULL) {
            printf("Error opening %s\n", AIO_MOUSE_TASK_TARGET_LOG_PATH);
            fclose(fptr);
            return 1;
        }
        fprintf(task_fptr,
                "elapsed_sec,task_index,task_name,phase,task_time_sec,"
                "target_x_m,target_y_m,target_vx_m_s,target_vy_m_s,"
                "target_fx_n,target_fy_n,active_fx_n,active_fy_n,"
                "torque_upper_deg,torque_lower_deg,"
                "upper_torque_nm,lower_torque_nm,upper_volt,lower_volt,"
                "force_scale\n");
    }

    /*
     * Keep AIO force validation independent from stale myRIO config.txt.
     * Use the original force-to-voltage scale for this AIO validation.
     * This is the earlier setting where larger force commands reach the
     * +/-10 V AO safety limit quickly.
     */
    sys_config.motor_driver_gain = AIO_FORCE_TEST_DRIVER_GAIN;
    sys_config.aio_force_limit_n = AIO_FORCE_TEST_LIMIT_N;

    if (is_torque_sequence) {
        double motor_factor = sys_config.motor_torque_constant *
                              sys_config.motor_gear_ratio;
        double max_torque_by_voltage = 0.0;

        if (motor_factor < 0.00001) motor_factor = 1.0;
        if (sys_config.motor_driver_gain > 0.00001) {
            max_torque_by_voltage = sys_config.ao_safety_limit_v *
                                    motor_factor /
                                    sys_config.motor_driver_gain;
        }

        if (sys_config.aio_torque_limit_nm <= 0.0 ||
            sys_config.aio_force_start_sec < 0.0 ||
            sys_config.aio_force_ramp_sec <= 0.0 ||
            sys_config.aio_force_hold_sec < 0.0 ||
            sys_config.aio_force_zero_sec < 0.0 ||
            sys_config.aio_force_tare_end_sec <= sys_config.aio_force_tare_start_sec) {
            printf("Invalid AIO torque-sequence timing or torque limit in config.txt\n");
            printf("  AIO_TORQUE_LIMIT_NM = %.9f\n", sys_config.aio_torque_limit_nm);
            printf("  AIO_FORCE_START_SEC = %.9f\n", sys_config.aio_force_start_sec);
            printf("  AIO_FORCE_RAMP_SEC = %.9f\n", sys_config.aio_force_ramp_sec);
            printf("  AIO_FORCE_HOLD_SEC = %.9f\n", sys_config.aio_force_hold_sec);
            printf("  AIO_FORCE_ZERO_SEC = %.9f\n", sys_config.aio_force_zero_sec);
            printf("  AIO_FORCE_TARE_START_SEC = %.9f\n", sys_config.aio_force_tare_start_sec);
            printf("  AIO_FORCE_TARE_END_SEC = %.9f\n", sys_config.aio_force_tare_end_sec);
            fclose(fptr);
            return 1;
        }

        for (i = 0; i < sys_config.aio_torque_pair_count; ++i) {
            double upper_tau = sys_config.aio_torque_pair_upper[i];
            double lower_tau = sys_config.aio_torque_pair_lower[i];
            double torque_mag = sqrt(upper_tau * upper_tau + lower_tau * lower_tau);
            if (torque_mag > sys_config.aio_torque_limit_nm) {
                printf("AIO_TORQUE_PAIR_%d magnitude %.9f exceeds AIO_TORQUE_LIMIT_NM = %.9f\n",
                       i, torque_mag, sys_config.aio_torque_limit_nm);
                fclose(fptr);
                return 1;
            }
            if (max_torque_by_voltage > 0.0 &&
                (fabs(upper_tau) > max_torque_by_voltage ||
                 fabs(lower_tau) > max_torque_by_voltage)) {
                printf("AIO_TORQUE_PAIR_%d exceeds AO voltage torque capacity = %.9f N*m\n",
                       i, max_torque_by_voltage);
                fclose(fptr);
                return 1;
            }
        }
    } else if (is_mouse_task) {
        double motor_factor = sys_config.motor_torque_constant *
                              sys_config.motor_gear_ratio;
        double max_torque_by_voltage = 0.0;

        if (motor_factor < 0.00001) motor_factor = 1.0;
        if (sys_config.motor_driver_gain > 0.00001) {
            max_torque_by_voltage = sys_config.ao_safety_limit_v *
                                    motor_factor /
                                    sys_config.motor_driver_gain;
        }

        if (sys_config.aio_mouse_task_duration_sec <= 0.0 ||
            sys_config.aio_mouse_task_zero_sec < 0.0 ||
            sys_config.aio_mouse_task_force_peak_n < 0.0 ||
            sys_config.aio_mouse_task_hold_force_n < 0.0 ||
            sys_config.aio_mouse_task_torque_limit_nm <= 0.0 ||
            sys_config.aio_force_start_sec < 0.0 ||
            sys_config.aio_force_tare_end_sec <= sys_config.aio_force_tare_start_sec) {
            printf("Invalid AIO mouse-task timing, force, or torque limit in config.txt\n");
            printf("  AIO_MOUSE_TASK_DURATION_SEC = %.9f\n",
                   sys_config.aio_mouse_task_duration_sec);
            printf("  AIO_MOUSE_TASK_ZERO_SEC = %.9f\n",
                   sys_config.aio_mouse_task_zero_sec);
            printf("  AIO_MOUSE_TASK_FORCE_PEAK_N = %.9f\n",
                   sys_config.aio_mouse_task_force_peak_n);
            printf("  AIO_MOUSE_TASK_HOLD_FORCE_N = %.9f\n",
                   sys_config.aio_mouse_task_hold_force_n);
            printf("  AIO_MOUSE_TASK_TORQUE_LIMIT_NM = %.9f\n",
                   sys_config.aio_mouse_task_torque_limit_nm);
            printf("  AIO_FORCE_START_SEC = %.9f\n", sys_config.aio_force_start_sec);
            printf("  AIO_FORCE_TARE_START_SEC = %.9f\n",
                   sys_config.aio_force_tare_start_sec);
            printf("  AIO_FORCE_TARE_END_SEC = %.9f\n",
                   sys_config.aio_force_tare_end_sec);
            if (task_fptr) fclose(task_fptr);
            fclose(fptr);
            return 1;
        }

        if (max_torque_by_voltage > 0.0 &&
            sys_config.aio_mouse_task_torque_limit_nm > max_torque_by_voltage) {
            printf("AIO_MOUSE_TASK_TORQUE_LIMIT_NM %.9f exceeds AO voltage torque capacity %.9f N*m\n",
                   sys_config.aio_mouse_task_torque_limit_nm,
                   max_torque_by_voltage);
            if (task_fptr) fclose(task_fptr);
            fclose(fptr);
            return 1;
        }

        for (i = 0; i < sys_config.aio_torque_pair_count; ++i) {
            double upper_tau = sys_config.aio_torque_pair_upper[i];
            double lower_tau = sys_config.aio_torque_pair_lower[i];
            double torque_mag = sqrt(upper_tau * upper_tau + lower_tau * lower_tau);
            if (torque_mag > sys_config.aio_torque_limit_nm) {
                printf("AIO_TORQUE_PAIR_%d magnitude %.9f exceeds AIO_TORQUE_LIMIT_NM = %.9f\n",
                       i, torque_mag, sys_config.aio_torque_limit_nm);
                if (task_fptr) fclose(task_fptr);
                fclose(fptr);
                return 1;
            }
            if (max_torque_by_voltage > 0.0 &&
                (fabs(upper_tau) > max_torque_by_voltage ||
                 fabs(lower_tau) > max_torque_by_voltage)) {
                printf("AIO_TORQUE_PAIR_%d exceeds AO voltage torque capacity = %.9f N*m\n",
                       i, max_torque_by_voltage);
                if (task_fptr) fclose(task_fptr);
                fclose(fptr);
                return 1;
            }
        }
    } else if (!is_voltage_sweep) {
        if (sys_config.aio_force_limit_n <= 0.0 ||
            sys_config.aio_force_start_sec < 0.0 ||
            sys_config.aio_force_ramp_sec <= 0.0 ||
            sys_config.aio_force_hold_sec < 0.0 ||
            sys_config.aio_force_zero_sec < 0.0 ||
            sys_config.aio_force_tare_end_sec <= sys_config.aio_force_tare_start_sec) {
            printf("Invalid AIO force-test timing or force limit in config.txt\n");
            printf("  AIO_FORCE_LIMIT_N = %.9f\n", sys_config.aio_force_limit_n);
            printf("  AIO_FORCE_START_SEC = %.9f\n", sys_config.aio_force_start_sec);
            printf("  AIO_FORCE_RAMP_SEC = %.9f\n", sys_config.aio_force_ramp_sec);
            printf("  AIO_FORCE_HOLD_SEC = %.9f\n", sys_config.aio_force_hold_sec);
            printf("  AIO_FORCE_ZERO_SEC = %.9f\n", sys_config.aio_force_zero_sec);
            printf("  AIO_FORCE_TARE_START_SEC = %.9f\n", sys_config.aio_force_tare_start_sec);
            printf("  AIO_FORCE_TARE_END_SEC = %.9f\n", sys_config.aio_force_tare_end_sec);
            fclose(fptr);
            return 1;
        }

        for (i = 0; i < sys_config.aio_force_pair_count; ++i) {
            if (fabs(sys_config.aio_force_pair_x[i]) > sys_config.aio_force_limit_n ||
                fabs(sys_config.aio_force_pair_y[i]) > sys_config.aio_force_limit_n) {
                printf("AIO_FORCE_PAIR_%d exceeds AIO_FORCE_LIMIT_N = %.6f N\n",
                       i, sys_config.aio_force_limit_n);
                fclose(fptr);
                return 1;
            }
        }
    } else {
        if (sys_config.aio_voltage_start_sec < 0.0 ||
            sys_config.aio_voltage_ramp_sec <= 0.0 ||
            sys_config.aio_voltage_hold_sec < 0.0 ||
            sys_config.aio_voltage_zero_sec < 0.0 ||
            sys_config.aio_voltage_tare_end_sec <= sys_config.aio_voltage_tare_start_sec) {
            printf("Invalid AIO voltage-sweep timing in config.txt\n");
            printf("  AIO_VOLTAGE_START_SEC = %.9f\n", sys_config.aio_voltage_start_sec);
            printf("  AIO_VOLTAGE_RAMP_SEC = %.9f\n", sys_config.aio_voltage_ramp_sec);
            printf("  AIO_VOLTAGE_HOLD_SEC = %.9f\n", sys_config.aio_voltage_hold_sec);
            printf("  AIO_VOLTAGE_ZERO_SEC = %.9f\n", sys_config.aio_voltage_zero_sec);
            printf("  AIO_VOLTAGE_TARE_START_SEC = %.9f\n", sys_config.aio_voltage_tare_start_sec);
            printf("  AIO_VOLTAGE_TARE_END_SEC = %.9f\n", sys_config.aio_voltage_tare_end_sec);
            fclose(fptr);
            return 1;
        }

        for (i = 0; i < sys_config.aio_voltage_pair_count; ++i) {
            if (fabs(sys_config.aio_voltage_pair_upper[i]) > sys_config.ao_safety_limit_v ||
                fabs(sys_config.aio_voltage_pair_lower[i]) > sys_config.ao_safety_limit_v) {
                printf("AIO_VOLTAGE_PAIR_%d exceeds AO_SAFETY_LIMIT_V = %.6f V\n",
                       i, sys_config.ao_safety_limit_v);
                fclose(fptr);
                return 1;
            }
        }
    }

    myRIO_dio_init_mapping(&dio);

    status = MyRio_Open();
    if (MyRio_IsNotSuccess(status)) {
        if (task_fptr) fclose(task_fptr);
        fclose(fptr);
        return status;
    }

    myRIO_aio_init(&aio);
    kf_system_init(&kf_sys);
    myRIO_aio_write_volts(&aio, 0.0, 0.0);

    time_t total_start_sec;
    uint64_t total_start_nsec;
    get_time_now(&total_start_sec, &total_start_nsec);

    const int USE_ANGLE_HOLD = 0;
    const double ANGLE_HOLD_KV_PER_DEG = 0.5;
    const double mode_start_sec = is_voltage_sweep ?
                                  sys_config.aio_voltage_start_sec :
                                  sys_config.aio_force_start_sec;
    const double mode_ramp_sec = is_voltage_sweep ?
                                 sys_config.aio_voltage_ramp_sec :
                                 (is_mouse_task ? 0.0 :
                                  sys_config.aio_force_ramp_sec);
    const double mode_hold_sec = is_voltage_sweep ?
                                 sys_config.aio_voltage_hold_sec :
                                 (is_mouse_task ?
                                  sys_config.aio_mouse_task_duration_sec :
                                  sys_config.aio_force_hold_sec);
    const double mode_zero_sec = is_voltage_sweep ?
                                 sys_config.aio_voltage_zero_sec :
                                 (is_mouse_task ?
                                  sys_config.aio_mouse_task_zero_sec :
                                  sys_config.aio_force_zero_sec);
    const double mode_tare_start_sec = is_voltage_sweep ?
                                       sys_config.aio_voltage_tare_start_sec :
                                       sys_config.aio_force_tare_start_sec;
    const double mode_tare_end_sec = is_voltage_sweep ?
                                     sys_config.aio_voltage_tare_end_sec :
                                     sys_config.aio_force_tare_end_sec;
    const int mode_pair_count = is_voltage_sweep ?
                                sys_config.aio_voltage_pair_count :
                                (is_torque_sequence ?
                                 sys_config.aio_torque_pair_count :
                                 (is_mouse_task ?
                                  sys_config.aio_torque_pair_count +
                                  (int)(sizeof(MOUSE_TASKS) / sizeof(MOUSE_TASKS[0])) :
                                  sys_config.aio_force_pair_count));
    const double test_segment_sec = is_mouse_task ?
                                    (mode_hold_sec + mode_zero_sec) :
                                    (mode_ramp_sec + mode_hold_sec + mode_zero_sec);

    double force_baseline_x = 0.0;
    double force_baseline_y = 0.0;
    double force_sum_x = 0.0;
    double force_sum_y = 0.0;
    int force_baseline_count = 0;
    int force_baseline_done = 0;

    double upper_deg0 = 0.0;
    double lower_deg0 = 0.0;
    double upper_deg_sum = 0.0;
    double lower_deg_sum = 0.0;
    int angle_baseline_count = 0;
    int angle_baseline_done = 0;

    int loop_count = 0;
    int count_too_late = 0;
    int sec_gate = 0;

    printf("==================================================\n");
    printf(" AIO TEST RUNNING: %s\n", aio_test_mode_name(sys_config.aio_test_mode));
    printf(" Log: %s\n", log_path);
        printf(" Timing: start = %.3f s, ramp = %.3f s, hold = %.3f s, zero = %.3f s\n",
               mode_start_sec, mode_ramp_sec, mode_hold_sec, mode_zero_sec);
        printf(" Force sensor factory imbalance: Fx = %.3f ue (%.3f mV/V), Fy = %.3f ue (%.3f mV/V), Fz = %.3f ue (%.3f mV/V)\n",
               sys_config.force_sensor_init_fx_strain_ue,
               sys_config.force_sensor_init_fx_mv_per_v,
               sys_config.force_sensor_init_fy_strain_ue,
               sys_config.force_sensor_init_fy_mv_per_v,
               sys_config.force_sensor_init_fz_strain_ue,
               sys_config.force_sensor_init_fz_mv_per_v);
    if (is_mouse_task) {
        printf(" Torque pairs first: %d, torque limit = %.6f N*m\n",
               sys_config.aio_torque_pair_count,
               sys_config.aio_torque_limit_nm);
        printf(" Mouse tasks after torque pairs: %d, duration = %.3f s, zero gap = %.3f s\n",
               mode_pair_count - sys_config.aio_torque_pair_count,
               sys_config.aio_mouse_task_duration_sec,
               sys_config.aio_mouse_task_zero_sec);
        printf(" Mouse force: moving peak = %.6f N, hold = %.6f N, torque limit = %.6f N*m\n",
               sys_config.aio_mouse_task_force_peak_n,
               sys_config.aio_mouse_task_hold_force_n,
               sys_config.aio_mouse_task_torque_limit_nm);
        printf(" Mouse task target log: %s\n", AIO_MOUSE_TASK_TARGET_LOG_PATH);
        printf(" Motor driver gain forced for AIO test: %.6f\n",
               sys_config.motor_driver_gain);
        printf(" Torque-to-voltage gain: %.6f V/Nm\n",
               sys_config.motor_driver_gain /
               (sys_config.motor_torque_constant * sys_config.motor_gear_ratio));
        for (i = 0; i < sys_config.aio_torque_pair_count; ++i) {
            printf(" Pair %d: upper_tau = %.9f N*m, lower_tau = %.9f N*m\n",
                   i,
                   sys_config.aio_torque_pair_upper[i],
                   sys_config.aio_torque_pair_lower[i]);
        }
        for (i = 0; i < mode_pair_count - sys_config.aio_torque_pair_count; ++i) {
            printf(" Mouse task %d: %s\n", i, MOUSE_TASKS[i].name);
        }
    } else if (is_torque_sequence) {
        printf(" Torque pairs: %d, limit = %.6f N*m\n",
               sys_config.aio_torque_pair_count, sys_config.aio_torque_limit_nm);
        printf(" Motor driver gain forced for AIO test: %.6f\n",
               sys_config.motor_driver_gain);
        printf(" Torque-to-voltage gain: %.6f V/Nm\n",
               sys_config.motor_driver_gain /
               (sys_config.motor_torque_constant * sys_config.motor_gear_ratio));
        for (i = 0; i < sys_config.aio_torque_pair_count; ++i) {
            printf(" Pair %d: upper_tau = %.9f N*m, lower_tau = %.9f N*m\n",
                   i,
                   sys_config.aio_torque_pair_upper[i],
                   sys_config.aio_torque_pair_lower[i]);
        }
    } else if (!is_voltage_sweep) {
        printf(" Force pairs: %d, limit = %.6f N\n",
               sys_config.aio_force_pair_count, sys_config.aio_force_limit_n);
        printf(" Motor driver gain forced for AIO test: %.6f\n",
               sys_config.motor_driver_gain);
        printf(" Torque-to-voltage gain: %.6f V/Nm\n",
               sys_config.motor_driver_gain /
               (sys_config.motor_torque_constant * sys_config.motor_gear_ratio));
        for (i = 0; i < sys_config.aio_force_pair_count; ++i) {
            printf(" Pair %d: Fx = %.6f N, Fy = %.6f N\n",
                   i, sys_config.aio_force_pair_x[i], sys_config.aio_force_pair_y[i]);
        }
    } else {
        printf(" Voltage pairs: %d, AO safety limit = %.6f V\n",
               sys_config.aio_voltage_pair_count, sys_config.ao_safety_limit_v);
        for (i = 0; i < sys_config.aio_voltage_pair_count; ++i) {
            printf(" Pair %d: upper = %.6f V, lower = %.6f V\n",
                   i,
                   sys_config.aio_voltage_pair_upper[i],
                   sys_config.aio_voltage_pair_lower[i]);
        }
    }
    printf("==================================================\n");

    while (myRIO_dio_read_loop_enable(&dio) == NiFpga_True) {
        time_t loop_start_sec;
        uint64_t loop_start_nsec;
        get_time_now(&loop_start_sec, &loop_start_nsec);

        double elapsed_sec = (double)(loop_start_sec - total_start_sec) +
                             ((double)loop_start_nsec - (double)total_start_nsec) * 1e-9;
        double t_now = (double)loop_start_sec + (double)loop_start_nsec * 1e-9;

        double v0 = myRIO_aio_read_fx(&aio);
        double v1 = myRIO_aio_read_fy(&aio);

        double force_raw_x = 0.0;
        double force_raw_y = 0.0;
        force_sensor_volts_to_force(v0, v1, &force_raw_x, &force_raw_y);

        if (!force_baseline_done) {
            if (elapsed_sec >= mode_tare_start_sec &&
                elapsed_sec <= mode_tare_end_sec) {
                force_sum_x += force_raw_x;
                force_sum_y += force_raw_y;
                force_baseline_count++;
            }

            if (elapsed_sec > mode_tare_end_sec) {
                if (force_baseline_count > 0) {
                    force_baseline_x = force_sum_x / (double)force_baseline_count;
                    force_baseline_y = force_sum_y / (double)force_baseline_count;
                } else {
                    force_baseline_x = force_raw_x;
                    force_baseline_y = force_raw_y;
                }
                force_baseline_done = 1;
            }
        }

        double force_zeroed_sensor_x = force_baseline_done ? (force_raw_x - force_baseline_x) : 0.0;
        double force_zeroed_sensor_y = force_baseline_done ? (force_raw_y - force_baseline_y) : 0.0;

        double upper_deg = 0.0;
        double lower_deg = 0.0;
        int stable = myRIO_dio_read_encoders_stable(&dio, &upper_deg, &lower_deg);

        kf_system_update(&kf_sys, t_now, stable,
                         upper_deg, lower_deg,
                         sys_config.kf_default_r_var,
                         sys_config.kf_default_q_acc,
                         0.0, 0.0, 0.09,
                         &upper_deg, &lower_deg,
                         NULL, NULL);

        apply_angle_bias_and_wrap(&upper_deg, &lower_deg,
                                  sys_config.calib.upper_bias_deg,
                                  sys_config.calib.lower_bias_deg,
                                  sys_config.calib.upper_rightedge_deg,
                                  sys_config.calib.lower_rightedge_deg);

        double pos_x = 0.0;
        double pos_y = 0.0;
        double vel_x = 0.0;
        double vel_y = 0.0;
        compute_kinematics_2link(upper_deg, lower_deg, 0.0, 0.0,
                                 sys_config.link_length_m,
                                 &pos_x, &pos_y, &vel_x, &vel_y);

        double force_zeroed_robot_x = 0.0;
        double force_zeroed_robot_y = 0.0;
        double sensor_correction_angle_deg = 0.0;
        force_sensor_to_robot_frame(force_zeroed_sensor_x, force_zeroed_sensor_y,
                                    upper_deg, lower_deg,
                                    &force_zeroed_robot_x, &force_zeroed_robot_y,
                                    &sensor_correction_angle_deg);

        double d_upper_deg = 0.0;
        double d_lower_deg = 0.0;
        if (elapsed_sec > 0.2 && elapsed_sec < 0.9) {
            upper_deg_sum += upper_deg;
            lower_deg_sum += lower_deg;
            angle_baseline_count++;
        } else if (elapsed_sec >= 0.9) {
            if (!angle_baseline_done) {
                if (angle_baseline_count > 0) {
                    upper_deg0 = upper_deg_sum / (double)angle_baseline_count;
                    lower_deg0 = lower_deg_sum / (double)angle_baseline_count;
                }
                angle_baseline_done = 1;
                printf("Angle baseline fixed: upper_deg0 = %f, lower_deg0 = %f, count = %d\n",
                       upper_deg0, lower_deg0, angle_baseline_count);
            }

            d_upper_deg = upper_deg - upper_deg0;
            d_lower_deg = lower_deg - lower_deg0;
        }

        int current_test = 0;
        int phase = AIO_PHASE_PREP;
        int tests_done = 0;
        double test_elapsed_sec = 0.0;
        double target_fx = sys_config.aio_force_pair_x[0];
        double target_fy = sys_config.aio_force_pair_y[0];
        double target_upper_volt = sys_config.aio_voltage_pair_upper[0];
        double target_lower_volt = sys_config.aio_voltage_pair_lower[0];
        double target_upper_torque = sys_config.aio_torque_pair_upper[0];
        double target_lower_torque = sys_config.aio_torque_pair_lower[0];
        double output_enabled = 0.0;
        double task_time_sec = 0.0;
        double target_task_x = 0.0;
        double target_task_y = 0.0;
        double target_task_vx = 0.0;
        double target_task_vy = 0.0;
        double torque_calc_upper_deg = 0.0;
        double torque_calc_lower_deg = 0.0;
        double task_force_scale = 1.0;
        const char *current_task_name = is_mouse_task ? MOUSE_TASKS[0].name : "";
        int mouse_sequence_is_torque_pair = 0;
        int mouse_task_index = 0;

        if (elapsed_sec >= mode_start_sec) {
            double sequence_elapsed_sec = elapsed_sec - mode_start_sec;
            current_test = (int)(sequence_elapsed_sec / test_segment_sec);

            if (current_test >= mode_pair_count) {
                tests_done = 1;
                current_test = mode_pair_count - 1;
                if (is_voltage_sweep) {
                    target_upper_volt = sys_config.aio_voltage_pair_upper[current_test];
                    target_lower_volt = sys_config.aio_voltage_pair_lower[current_test];
                    target_fx = 0.0;
                    target_fy = 0.0;
                } else if (is_torque_sequence) {
                    target_upper_torque = sys_config.aio_torque_pair_upper[current_test];
                    target_lower_torque = sys_config.aio_torque_pair_lower[current_test];
                    target_fx = 0.0;
                    target_fy = 0.0;
                } else if (is_mouse_task) {
                    mouse_task_index = current_test - sys_config.aio_torque_pair_count;
                    if (mouse_task_index >= 0 &&
                        mouse_task_index < (int)(sizeof(MOUSE_TASKS) / sizeof(MOUSE_TASKS[0]))) {
                        current_task_name = MOUSE_TASKS[mouse_task_index].name;
                        task_time_sec = sys_config.aio_mouse_task_duration_sec;
                        mouse_task_sample(&MOUSE_TASKS[mouse_task_index],
                                          task_time_sec,
                                          sys_config.aio_mouse_task_duration_sec,
                                          &target_task_x, &target_task_y,
                                          &target_task_vx, &target_task_vy,
                                          &target_fx, &target_fy);
                    }
                    target_fx = 0.0;
                    target_fy = 0.0;
                } else {
                    target_fx = sys_config.aio_force_pair_x[current_test];
                    target_fy = sys_config.aio_force_pair_y[current_test];
                }
                phase = AIO_PHASE_DONE;
            } else {
                test_elapsed_sec = sequence_elapsed_sec -
                                   (double)current_test * test_segment_sec;
                if (is_mouse_task && current_test < sys_config.aio_torque_pair_count) {
                    mouse_sequence_is_torque_pair = 1;
                    current_task_name = "torque_sequence_pair";
                    target_upper_torque = sys_config.aio_torque_pair_upper[current_test];
                    target_lower_torque = sys_config.aio_torque_pair_lower[current_test];
                    target_fx = 0.0;
                    target_fy = 0.0;

                    if (test_elapsed_sec < sys_config.aio_force_ramp_sec) {
                        phase = AIO_PHASE_RAMP;
                        output_enabled = test_elapsed_sec / sys_config.aio_force_ramp_sec;
                    } else if (test_elapsed_sec < sys_config.aio_force_ramp_sec +
                                               sys_config.aio_force_hold_sec) {
                        phase = AIO_PHASE_HOLD;
                        output_enabled = 1.0;
                    } else {
                        phase = AIO_PHASE_ZERO;
                        output_enabled = 0.0;
                    }
                } else if (is_mouse_task) {
                    mouse_task_index = current_test - sys_config.aio_torque_pair_count;
                    current_task_name = MOUSE_TASKS[mouse_task_index].name;
                    task_time_sec = clamp_double(test_elapsed_sec,
                                                 0.0,
                                                 sys_config.aio_mouse_task_duration_sec);
                    mouse_task_sample(&MOUSE_TASKS[mouse_task_index],
                                      task_time_sec,
                                      sys_config.aio_mouse_task_duration_sec,
                                      &target_task_x, &target_task_y,
                                      &target_task_vx, &target_task_vy,
                                      &target_fx, &target_fy);
                    limit_mouse_task_force_by_actual_torque(upper_deg,
                                                            lower_deg,
                                                            &target_fx,
                                                            &target_fy,
                                                            &torque_calc_upper_deg,
                                                            &torque_calc_lower_deg,
                                                            &target_upper_torque,
                                                            &target_lower_torque,
                                                            &task_force_scale);

                    if (test_elapsed_sec < sys_config.aio_mouse_task_duration_sec) {
                        phase = AIO_PHASE_HOLD;
                        output_enabled = 1.0;
                    } else {
                        phase = AIO_PHASE_ZERO;
                        output_enabled = 0.0;
                        target_fx = 0.0;
                        target_fy = 0.0;
                        target_upper_torque = 0.0;
                        target_lower_torque = 0.0;
                    }
                } else if (is_voltage_sweep) {
                    target_upper_volt = sys_config.aio_voltage_pair_upper[current_test];
                    target_lower_volt = sys_config.aio_voltage_pair_lower[current_test];
                    target_fx = 0.0;
                    target_fy = 0.0;
                } else if (is_torque_sequence) {
                    target_upper_torque = sys_config.aio_torque_pair_upper[current_test];
                    target_lower_torque = sys_config.aio_torque_pair_lower[current_test];
                    target_fx = 0.0;
                    target_fy = 0.0;
                } else {
                    target_fx = sys_config.aio_force_pair_x[current_test];
                    target_fy = sys_config.aio_force_pair_y[current_test];
                }

                if (!is_mouse_task) {
                    if (test_elapsed_sec < mode_ramp_sec) {
                        phase = AIO_PHASE_RAMP;
                        output_enabled = test_elapsed_sec / mode_ramp_sec;
                    } else if (test_elapsed_sec < mode_ramp_sec + mode_hold_sec) {
                        phase = AIO_PHASE_HOLD;
                        output_enabled = 1.0;
                    } else {
                        phase = AIO_PHASE_ZERO;
                        output_enabled = 0.0;
                    }
                }
            }
        }

        double force_x_active = target_fx * output_enabled;
        double force_y_active = target_fy * output_enabled;

        double upper_torque = 0.0;
        double lower_torque = 0.0;
        double upper_volt = 0.0;
        double lower_volt = 0.0;
        if (is_voltage_sweep) {
            upper_volt = target_upper_volt * output_enabled;
            lower_volt = target_lower_volt * output_enabled;
        } else if (is_mouse_task) {
            upper_torque = target_upper_torque * output_enabled;
            lower_torque = target_lower_torque * output_enabled;
            torques_to_volts(upper_torque, lower_torque,
                             &upper_volt, &lower_volt);
            if (mouse_sequence_is_torque_pair) {
                torques_to_force(target_upper_torque, target_lower_torque,
                                 upper_deg, lower_deg,
                                 sys_config.link_length_m,
                                 &target_fx, &target_fy);
                torques_to_force(upper_torque, lower_torque,
                                 upper_deg, lower_deg,
                                 sys_config.link_length_m,
                                 &force_x_active, &force_y_active);
            }
        } else if (is_torque_sequence) {
            upper_torque = target_upper_torque * output_enabled;
            lower_torque = target_lower_torque * output_enabled;
            torques_to_volts(upper_torque, lower_torque,
                             &upper_volt, &lower_volt);
            torques_to_force(target_upper_torque, target_lower_torque,
                             upper_deg, lower_deg,
                             sys_config.link_length_m,
                             &target_fx, &target_fy);
            torques_to_force(upper_torque, lower_torque,
                             upper_deg, lower_deg,
                             sys_config.link_length_m,
                             &force_x_active, &force_y_active);
        } else {
            compute_torques_and_volts(force_x_active, force_y_active,
                                      upper_deg, lower_deg,
                                      sys_config.link_length_m,
                                      &upper_torque, &lower_torque,
                                      &upper_volt, &lower_volt);
        }

        double upper_hold_volt = 0.0;
        double lower_hold_volt = 0.0;
        if (!is_voltage_sweep && USE_ANGLE_HOLD && angle_baseline_done &&
            (phase == AIO_PHASE_RAMP || phase == AIO_PHASE_HOLD)) {
            upper_hold_volt = -ANGLE_HOLD_KV_PER_DEG * d_upper_deg;
            lower_hold_volt =  ANGLE_HOLD_KV_PER_DEG * d_lower_deg;
            upper_volt += upper_hold_volt;
            lower_volt += lower_hold_volt;
        }

        upper_volt = clamp_double(upper_volt, -sys_config.ao_safety_limit_v, sys_config.ao_safety_limit_v);
        lower_volt = clamp_double(lower_volt, -sys_config.ao_safety_limit_v, sys_config.ao_safety_limit_v);

        if (phase != AIO_PHASE_PREP && phase != AIO_PHASE_DONE) {
            if (is_mouse_task || (loop_count % 2) == 0) {
                myRIO_aio_write_volts(&aio, upper_volt, lower_volt);
            }
        } else {
            myRIO_aio_write_volts(&aio, 0.0, 0.0);
        }

        time_t loop_end_sec;
        uint64_t loop_end_nsec;
        pace_to_period_ns(AIO_LOOP_PERIOD_NS,
                          loop_start_sec, loop_start_nsec,
                          &loop_end_sec, &loop_end_nsec,
                          &count_too_late);

        if (task_fptr && !mouse_sequence_is_torque_pair && phase == AIO_PHASE_HOLD) {
            fprintf(task_fptr,
                    "%.9f,%d,%s,%s,%.9f,"
                    "%.9f,%.9f,%.9f,%.9f,"
                    "%.9f,%.9f,%.9f,%.9f,"
                    "%.9f,%.9f,"
                    "%.12f,%.12f,%.9f,%.9f,"
                    "%.9f\n",
                    elapsed_sec,
                    mouse_task_index,
                    current_task_name,
                    aio_phase_name(phase),
                    task_time_sec,
                    target_task_x,
                    target_task_y,
                    target_task_vx,
                    target_task_vy,
                    target_fx,
                    target_fy,
                    force_x_active,
                    force_y_active,
                    torque_calc_upper_deg,
                    torque_calc_lower_deg,
                    upper_torque,
                    lower_torque,
                    upper_volt,
                    lower_volt,
                    task_force_scale);
        }

        fprintf(fptr,
                "%ld,%llu,"
                "%.9f,%.9f,"
                "%.9f,%.9f,%.9f,%.9f,"
                "%.9f,%.9f,"
                "%.9f,%.9f,"
                "%.9f,%.9f,"
                "%.12f,%.12f,"
                "%.9f,%.9f,"
                "%.9f,"
                "%.9f,%.9f,"
                "%.9f,%.9f\n",
                (long)(loop_end_sec - total_start_sec),
                (unsigned long long)loop_end_nsec,
                v0, v1,
                force_raw_x, force_raw_y, force_zeroed_robot_x, force_zeroed_robot_y,
                upper_deg, lower_deg,
                -target_fx, -target_fy,
                target_fx, target_fy,
                upper_torque, lower_torque,
                upper_volt, lower_volt,
                output_enabled,
                d_upper_deg, d_lower_deg,
                upper_hold_volt, lower_hold_volt);

        if ((loop_end_sec - total_start_sec) > sec_gate) {
            printf("\n[AIO force sequence log: first 23 columns keep old format]\n");
            printf("print_time = %ld, elapsed_sec = %.6f, test = %d, phase = %s, output_enabled = %.6f\n",
                   (long)(loop_end_sec - total_start_sec), elapsed_sec,
                   current_test, aio_phase_name(phase), output_enabled);
            printf("AIO raw voltage: v0 = %.6f V, v1 = %.6f V\n", v0, v1);
            printf("force calibrated sensor-frame: FHx = %.6f N, FHy = %.6f N\n", force_raw_x, force_raw_y);
            printf("force calibrated+zeroed sensor-frame: dFHx = %.6f N, dFHy = %.6f N\n",
                   force_zeroed_sensor_x, force_zeroed_sensor_y);
            printf("force calibrated+zeroed+rotated robot-frame: dFHx = %.6f N, dFHy = %.6f N\n",
                   force_zeroed_robot_x, force_zeroed_robot_y);
            printf("sensor correction: positive rotation angle = %.6f deg\n",
                   sensor_correction_angle_deg);
            printf("force baseline: FHx0 = %.6f N, FHy0 = %.6f N, done = %d, count = %d\n",
                   force_baseline_x, force_baseline_y, force_baseline_done, force_baseline_count);
            printf("angle used for torque: upper = %.6f deg, lower = %.6f deg\n",
                   upper_deg, lower_deg);
            printf("angle change from baseline: d_upper = %.6f deg, d_lower = %.6f deg\n",
                   d_upper_deg, d_lower_deg);
            printf("current endpoint: x = %.6f m, y = %.6f m\n", pos_x, pos_y);
            if (is_mouse_task) {
                printf("mouse task: %s, task_time = %.6f s\n",
                       current_task_name, task_time_sec);
                printf("target endpoint: x = %.6f m, y = %.6f m, vx = %.6f m/s, vy = %.6f m/s\n",
                       target_task_x, target_task_y,
                       target_task_vx, target_task_vy);
                printf("target endpoint force: robot = (%.6f, %.6f), active = (%.6f, %.6f), scale = %.6f\n",
                       target_fx, target_fy,
                       force_x_active, force_y_active,
                       task_force_scale);
                printf("torque calculation angle: upper = %.6f deg, lower = %.6f deg\n",
                       torque_calc_upper_deg, torque_calc_lower_deg);
            } else if (is_voltage_sweep) {
                printf("target voltage: upper = %.6f V, lower = %.6f V, active = (%.6f, %.6f)\n",
                       target_upper_volt, target_lower_volt,
                       upper_volt, lower_volt);
            } else if (is_torque_sequence) {
                printf("target torque: upper = %.9f N*m, lower = %.9f N*m, active = (%.9f, %.9f)\n",
                       target_upper_torque, target_lower_torque,
                       upper_torque, lower_torque);
                printf("equiv target force: robot = (%.6f, %.6f), active = (%.6f, %.6f)\n",
                       target_fx, target_fy,
                       force_x_active, force_y_active);
            } else {
                printf("target command: sensor = (%.6f, %.6f), robot = (%.6f, %.6f), active = (%.6f, %.6f)\n",
                       -target_fx, -target_fy, target_fx, target_fy,
                       force_x_active, force_y_active);
            }
            printf("torque command: upper = %.9f N*m, lower = %.9f N*m\n",
                   upper_torque, lower_torque);
            printf("AO voltage: upper = %.6f V, lower = %.6f V\n", upper_volt, lower_volt);
            printf("loop exec approx nsec: %llu\n",
                   (unsigned long long)(abs_time_ns(loop_end_sec, loop_end_nsec) -
                                        abs_time_ns(loop_start_sec, loop_start_nsec)));
            printf("\n");

            sec_gate++;
        }

        if (tests_done) {
            myRIO_aio_write_volts(&aio, 0.0, 0.0);
            printf("AIO %s complete. Output set to 0 V.\n",
                   aio_test_mode_name(sys_config.aio_test_mode));
            break;
        }

        loop_count++;
    }

    myRIO_aio_write_volts(&aio, 0.0, 0.0);
    printf("rate of too late loop: %d/%d\n", count_too_late, loop_count);

    if (task_fptr) fclose(task_fptr);
    fclose(fptr);
    MyRio_Close();
    return status;
}
