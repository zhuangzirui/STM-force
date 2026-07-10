#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app_config.h"

#define APP_CONFIG_FORCE_MOUSE_TASK_MODE 0

/* Define the global configuration instance here */
SystemConfig sys_config;

/* =================================================================
 * SECTION 1: Functions
 * ================================================================= */

/* * Function: trim
 * -----------------------------------------------------------------
 * Helper to remove whitespace from both ends of a string in-place.
 * Handles spaces, newlines (\n), and carriage returns (\r).
 */
static void trim(char *s) {
    char *p = s;
    int l = strlen(p);

    /* 1. Trim trailing whitespace */
    while(l > 0 && (p[l-1] == '\n' || p[l-1] == '\r' || p[l-1] == ' '))
        p[--l] = 0;

    /* 2. Trim leading whitespace */
    while(*p && *p == ' ')
        p++;

    /* 3. Move trimmed string to beginning */
    if(p != s)
        memmove(s, p, strlen(p)+1);
}

static void set_eight_direction_force_pairs(void) {
    const double inv_sqrt2 = 0.70710678;
    const double dirs[8][2] = {
        {1.0, 0.0},
        {-1.0, 0.0},
        {0.0, 1.0},
        {0.0, -1.0},
        {inv_sqrt2, inv_sqrt2},
        {inv_sqrt2, -inv_sqrt2},
        {-inv_sqrt2, inv_sqrt2},
        {-inv_sqrt2, -inv_sqrt2}
    };
    const double mags[5] = {0.1, 0.2, 0.3, 0.4, 0.5};
    int i;
    int d;
    int m;
    int pair_idx = 0;

    sys_config.aio_force_pair_count = 40;
    for (i = 0; i < AIO_FORCE_PAIR_MAX; ++i) {
        sys_config.aio_force_pair_x[i] = 0.0;
        sys_config.aio_force_pair_y[i] = 0.0;
    }

    for (d = 0; d < 8; ++d) {
        for (m = 0; m < 5; ++m) {
            sys_config.aio_force_pair_x[pair_idx] = dirs[d][0] * mags[m];
            sys_config.aio_force_pair_y[pair_idx] = dirs[d][1] * mags[m];
            ++pair_idx;
        }
    }
}

static void set_eight_direction_torque_pairs(void) {
    const double inv_sqrt2 = 0.70710678;
    const double dirs[8][2] = {
        {1.0, 0.0},
        {-1.0, 0.0},
        {0.0, 1.0},
        {0.0, -1.0},
        {inv_sqrt2, inv_sqrt2},
        {inv_sqrt2, -inv_sqrt2},
        {-inv_sqrt2, inv_sqrt2},
        {-inv_sqrt2, -inv_sqrt2}
    };
    const double mags[5] = {0.005, 0.010, 0.015, 0.020, 0.025};
    int i;
    int d;
    int m;
    int pair_idx = 0;

    sys_config.aio_torque_pair_count = 40;
    for (i = 0; i < AIO_TORQUE_PAIR_MAX; ++i) {
        sys_config.aio_torque_pair_upper[i] = 0.0;
        sys_config.aio_torque_pair_lower[i] = 0.0;
    }

    for (d = 0; d < 8; ++d) {
        for (m = 0; m < 5; ++m) {
            sys_config.aio_torque_pair_upper[pair_idx] = dirs[d][0] * mags[m];
            sys_config.aio_torque_pair_lower[pair_idx] = dirs[d][1] * mags[m];
            ++pair_idx;
        }
    }
}

static void force_mouse_task_defaults(void) {
    sys_config.aio_test_mode = AIO_TEST_MODE_MOUSE_TASK;

    sys_config.aio_force_start_sec = 1.2;
    sys_config.aio_force_ramp_sec = 0.2;
    sys_config.aio_force_hold_sec = 1.2;
    sys_config.aio_force_zero_sec = 0.5;
    sys_config.aio_force_tare_start_sec = 0.2;
    sys_config.aio_force_tare_end_sec = 1.0;

    set_eight_direction_torque_pairs();
    sys_config.aio_torque_limit_nm = 0.043;

    sys_config.aio_mouse_task_duration_sec = 3.0;
    sys_config.aio_mouse_task_zero_sec = 0.5;
    sys_config.aio_mouse_task_force_peak_n = 0.3;
    sys_config.aio_mouse_task_hold_force_n = 0.3;
    sys_config.aio_mouse_task_torque_limit_nm = 0.043;
}

/* =================================================================
 * SECTION 2: Loader Implementation
 * ================================================================= */

/* * Function: app_config_load
 * -----------------------------------------------------------------
 * Purpose:
 * Opens the specified configuration file, parses it line by line,
 * and updates the global 'sys_config' instance.
 *
 * * Logic:
 * 1. Load Hardcoded Defaults (Safety Fallback).
 * 2. Try to open the file.
 * 3. If file exists, override defaults with file values.
 *
 * Returns: 0 on success, -1 if file not found (defaults still set).
 */
int app_config_load(const char *filename) {
    FILE *fp = NULL;
    char line[128];
    char *key, *val;
    int i;

    /* ---------------------------------------------------------
     * 1. Set Default Values (Fallback Safety)
     * ---------------------------------------------------------
     * These values are used if config.txt is missing or if specific
     * keys are not found in the file.
     */
    
    // Network Defaults
    strcpy(sys_config.server_send_ip, "172.22.11.1");
    sys_config.server_send_port = 8193;
    strcpy(sys_config.server_listen_ip, "172.22.11.2");
    sys_config.server_listen_port = 61558;

    // Timing Defaults
    sys_config.loop_period_ns = 250000; // 4kHz
    sys_config.rx_update_div = 4;
    sys_config.tx_div = 2;

    // Safety & Physics Defaults
    sys_config.ao_safety_limit_v = 10.0;
    sys_config.link_length_m = 0.06;
    sys_config.watchdog_timeout_ms = 200;

    // Motor Defaults
    sys_config.motor_torque_constant = 1.2;
    sys_config.motor_gear_ratio = 35.9;
    sys_config.motor_driver_gain = 10000.0;

    // Force sensor factory initial imbalance (manufacturer table)
    sys_config.force_sensor_init_fx_strain_ue = -960.0;
    sys_config.force_sensor_init_fy_strain_ue = 222.0;
    sys_config.force_sensor_init_fz_strain_ue = 152.0;
    sys_config.force_sensor_init_fx_mv_per_v = -0.480;
    sys_config.force_sensor_init_fy_mv_per_v = 0.111;
    sys_config.force_sensor_init_fz_mv_per_v = 0.076;

    // Calibration Defaults (Nested Struct)
    sys_config.calib.upper_bias_deg = 0.0;
    sys_config.calib.lower_bias_deg = 0.0;
    sys_config.calib.upper_rightedge_deg = -4.7571;
    sys_config.calib.lower_rightedge_deg = -333.2043;

    // Filter Defaults
    sys_config.kf_default_r_var = 1e-10;
    sys_config.kf_default_q_acc = 0.3;

    // water pumps setting
    sys_config.pulse_sw = 10;
    sys_config.water_per_pulse = 1.5;
    sys_config.water_per_min = 0.5;

    // AIO force-test defaults
    set_eight_direction_force_pairs();
    sys_config.aio_force_limit_n = 0.5;
    sys_config.aio_force_start_sec = 1.2;
    sys_config.aio_force_ramp_sec = 0.2;
    sys_config.aio_force_hold_sec = 1.2;
    sys_config.aio_force_zero_sec = 0.5;
    sys_config.aio_force_tare_start_sec = 0.2;
    sys_config.aio_force_tare_end_sec = 1.0;

    // AIO mode default
    sys_config.aio_test_mode = AIO_TEST_MODE_FORCE_SEQUENCE;
    sys_config.aio_voltage_pair_count = 9;
    for (i = 0; i < AIO_VOLTAGE_PAIR_MAX; ++i) {
        sys_config.aio_voltage_pair_upper[i] = 0.0;
        sys_config.aio_voltage_pair_lower[i] = 0.0;
    }
    sys_config.aio_voltage_pair_upper[0] = 0.0;
    sys_config.aio_voltage_pair_lower[0] = 0.0;
    sys_config.aio_voltage_pair_upper[1] = 2.0;
    sys_config.aio_voltage_pair_lower[1] = 0.0;
    sys_config.aio_voltage_pair_upper[2] = -2.0;
    sys_config.aio_voltage_pair_lower[2] = 0.0;
    sys_config.aio_voltage_pair_upper[3] = 0.0;
    sys_config.aio_voltage_pair_lower[3] = 2.0;
    sys_config.aio_voltage_pair_upper[4] = 0.0;
    sys_config.aio_voltage_pair_lower[4] = -2.0;
    sys_config.aio_voltage_pair_upper[5] = 2.0;
    sys_config.aio_voltage_pair_lower[5] = 2.0;
    sys_config.aio_voltage_pair_upper[6] = 2.0;
    sys_config.aio_voltage_pair_lower[6] = -2.0;
    sys_config.aio_voltage_pair_upper[7] = -2.0;
    sys_config.aio_voltage_pair_lower[7] = 2.0;
    sys_config.aio_voltage_pair_upper[8] = -2.0;
    sys_config.aio_voltage_pair_lower[8] = -2.0;
    sys_config.aio_voltage_start_sec = 1.2;
    sys_config.aio_voltage_ramp_sec = 0.5;
    sys_config.aio_voltage_hold_sec = 2.0;
    sys_config.aio_voltage_zero_sec = 1.0;
    sys_config.aio_voltage_tare_start_sec = 0.2;
    sys_config.aio_voltage_tare_end_sec = 1.0;

    // AIO direct torque-sequence defaults
    set_eight_direction_torque_pairs();
    sys_config.aio_torque_limit_nm = 0.043;

    // Representative mouse-task defaults
    sys_config.aio_mouse_task_duration_sec = 3.0;
    sys_config.aio_mouse_task_zero_sec = 0.5;
    sys_config.aio_mouse_task_force_peak_n = 0.3;
    sys_config.aio_mouse_task_hold_force_n = 0.3;
    sys_config.aio_mouse_task_torque_limit_nm = 0.043;

    /* ---------------------------------------------------------
     * 2. Open and Read File
     * --------------------------------------------------------- */
    fp = fopen(filename, "r");
    if (!fp) {
#if APP_CONFIG_FORCE_MOUSE_TASK_MODE
        force_mouse_task_defaults();
        printf("[Config] Compiled override: AIO_TEST_MODE=MOUSE_TASK\n");
#endif
        printf("[Config] File '%s' not found. Using compiled defaults.\n", filename);
        return -1;
    }

    printf("[Config] Loading parameters from %s...\n", filename);

    while (fgets(line, sizeof(line), fp)) {
        /* Skip comments (#) and empty lines */
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;

        /* Split line by '=' */
        key = strtok(line, "=");
        val = strtok(NULL, "\n");

        if (key && val) {
            trim(key);
            trim(val);

            /* --- Network Configuration --- */
            if (strcmp(key, "SERVER_SEND_IP") == 0) {
                strcpy(sys_config.server_send_ip, val);
            } else if (strcmp(key, "SERVER_SEND_PORT") == 0) {
                sys_config.server_send_port = atoi(val);
            } else if (strcmp(key, "SERVER_LISTEN_IP") == 0) {
                strcpy(sys_config.server_listen_ip, val);
            } else if (strcmp(key, "SERVER_LISTEN_PORT") == 0) {
                sys_config.server_listen_port = atoi(val);
            }
            
            /* --- Timing Configuration --- */
            else if (strcmp(key, "LOOP_PERIOD_NS") == 0) {
                sys_config.loop_period_ns = strtoull(val, NULL, 10);
            } else if (strcmp(key, "RX_UPDATE_DIV") == 0) {
                sys_config.rx_update_div = atoi(val);
            } else if (strcmp(key, "TX_DIV") == 0) {
                sys_config.tx_div = atoi(val);
            }
            
            /* --- Safety & Physics --- */
            else if (strcmp(key, "AO_SAFETY_LIMIT_V") == 0) {
                sys_config.ao_safety_limit_v = atof(val);
            } else if (strcmp(key, "LINK_LENGTH_M") == 0) {
                sys_config.link_length_m = atof(val);
            } else if (strcmp(key, "WATCHDOG_TIMEOUT_MS") == 0) {
                sys_config.watchdog_timeout_ms = atoi(val);
            }
            
            /* --- Motor Parameters --- */
            else if (strcmp(key, "MOTOR_TORQUE_CONSTANT") == 0) {
                sys_config.motor_torque_constant = atof(val);
            } else if (strcmp(key, "MOTOR_GEAR_RATIO") == 0) {
                sys_config.motor_gear_ratio = atof(val);
            } else if (strcmp(key, "MOTOR_DRIVER_GAIN") == 0) {
                sys_config.motor_driver_gain = atof(val);
            }

            /* --- Force Sensor Factory Initial Imbalance --- */
            else if (strcmp(key, "FORCE_SENSOR_INIT_FX_STRAIN_UE") == 0) {
                sys_config.force_sensor_init_fx_strain_ue = atof(val);
            } else if (strcmp(key, "FORCE_SENSOR_INIT_FY_STRAIN_UE") == 0) {
                sys_config.force_sensor_init_fy_strain_ue = atof(val);
            } else if (strcmp(key, "FORCE_SENSOR_INIT_FZ_STRAIN_UE") == 0) {
                sys_config.force_sensor_init_fz_strain_ue = atof(val);
            } else if (strcmp(key, "FORCE_SENSOR_INIT_FX_MV_PER_V") == 0) {
                sys_config.force_sensor_init_fx_mv_per_v = atof(val);
            } else if (strcmp(key, "FORCE_SENSOR_INIT_FY_MV_PER_V") == 0) {
                sys_config.force_sensor_init_fy_mv_per_v = atof(val);
            } else if (strcmp(key, "FORCE_SENSOR_INIT_FZ_MV_PER_V") == 0) {
                sys_config.force_sensor_init_fz_mv_per_v = atof(val);
            }
            
            /* --- Calibration Data (Updated to use .calib sub-struct) --- */
            else if (strcmp(key, "CALIB_UPPER_BIAS_DEG") == 0) {
                sys_config.calib.upper_bias_deg = atof(val);
            } else if (strcmp(key, "CALIB_LOWER_BIAS_DEG") == 0) {
                sys_config.calib.lower_bias_deg = atof(val);
            }
            else if (strcmp(key, "CALIB_UPPER_WRAP_DEG") == 0) {
                sys_config.calib.upper_rightedge_deg = atof(val);
            } else if (strcmp(key, "CALIB_LOWER_WRAP_DEG") == 0) {
                sys_config.calib.lower_rightedge_deg = atof(val);
            }
            

            /* --- Kalman Filter Settings --- */
            else if (strcmp(key, "KF_DEFAULT_R_VAR") == 0) {
                sys_config.kf_default_r_var = atof(val);
            } else if (strcmp(key, "KF_DEFAULT_Q_ACC") == 0) {
                sys_config.kf_default_q_acc = atof(val);
            }

            /* --- Water pumps Settings --- */
            else if (strcmp(key, "PULSE_SWITCH") == 0) {
				sys_config.pulse_sw = atoi(val);
			} else if (strcmp(key, "WATER_AMOUNT_PER_PULSE") == 0) {
				sys_config.water_per_pulse = atof(val);
			} else if (strcmp(key, "WATER_AMOUNT_PER_MIN") == 0) {
				sys_config.water_per_min = atof(val);
			}

            /* --- AIO force-test settings --- */
            else if (strcmp(key, "AIO_TEST_MODE") == 0) {
                if (strcmp(val, "MOUSE_TASK") == 0) {
                    sys_config.aio_test_mode = AIO_TEST_MODE_MOUSE_TASK;
                } else if (strcmp(val, "TORQUE_SEQUENCE") == 0) {
                    sys_config.aio_test_mode = AIO_TEST_MODE_TORQUE_SEQUENCE;
                } else if (strcmp(val, "VOLTAGE_SWEEP") == 0) {
                    sys_config.aio_test_mode = AIO_TEST_MODE_VOLTAGE_SWEEP;
                } else {
                    sys_config.aio_test_mode = AIO_TEST_MODE_FORCE_SEQUENCE;
                }
            } else if (strcmp(key, "AIO_FORCE_PAIR_COUNT") == 0) {
                sys_config.aio_force_pair_count = atoi(val);
                if (sys_config.aio_force_pair_count < 1) {
                    sys_config.aio_force_pair_count = 1;
                } else if (sys_config.aio_force_pair_count > AIO_FORCE_PAIR_MAX) {
                    sys_config.aio_force_pair_count = AIO_FORCE_PAIR_MAX;
                }
            } else if (strncmp(key, "AIO_FORCE_PAIR_", 15) == 0) {
                int pair_idx = atoi(key + 15);
                double fx = 0.0;
                double fy = 0.0;
                if (pair_idx >= 0 && pair_idx < AIO_FORCE_PAIR_MAX &&
                    sscanf(val, "%lf,%lf", &fx, &fy) == 2) {
                    sys_config.aio_force_pair_x[pair_idx] = fx;
                    sys_config.aio_force_pair_y[pair_idx] = fy;
                }
            } else if (strcmp(key, "AIO_FORCE_LIMIT_N") == 0) {
                sys_config.aio_force_limit_n = atof(val);
            } else if (strcmp(key, "AIO_FORCE_START_SEC") == 0) {
                sys_config.aio_force_start_sec = atof(val);
            } else if (strcmp(key, "AIO_FORCE_RAMP_SEC") == 0) {
                sys_config.aio_force_ramp_sec = atof(val);
            } else if (strcmp(key, "AIO_FORCE_HOLD_SEC") == 0) {
                sys_config.aio_force_hold_sec = atof(val);
            } else if (strcmp(key, "AIO_FORCE_ZERO_SEC") == 0) {
                sys_config.aio_force_zero_sec = atof(val);
            } else if (strcmp(key, "AIO_FORCE_TARE_START_SEC") == 0) {
                sys_config.aio_force_tare_start_sec = atof(val);
            } else if (strcmp(key, "AIO_FORCE_TARE_END_SEC") == 0) {
                sys_config.aio_force_tare_end_sec = atof(val);
            } else if (strcmp(key, "AIO_TORQUE_LIMIT_NM") == 0) {
                sys_config.aio_torque_limit_nm = atof(val);
            } else if (strcmp(key, "AIO_TORQUE_PAIR_COUNT") == 0) {
                sys_config.aio_torque_pair_count = atoi(val);
                if (sys_config.aio_torque_pair_count < 1) {
                    sys_config.aio_torque_pair_count = 1;
                } else if (sys_config.aio_torque_pair_count > AIO_TORQUE_PAIR_MAX) {
                    sys_config.aio_torque_pair_count = AIO_TORQUE_PAIR_MAX;
                }
            } else if (strncmp(key, "AIO_TORQUE_PAIR_", 16) == 0) {
                int pair_idx = atoi(key + 16);
                double upper_tau = 0.0;
                double lower_tau = 0.0;
                if (pair_idx >= 0 && pair_idx < AIO_TORQUE_PAIR_MAX &&
                    sscanf(val, "%lf,%lf", &upper_tau, &lower_tau) == 2) {
                    sys_config.aio_torque_pair_upper[pair_idx] = upper_tau;
                    sys_config.aio_torque_pair_lower[pair_idx] = lower_tau;
                }
            } else if (strcmp(key, "AIO_MOUSE_TASK_DURATION_SEC") == 0) {
                sys_config.aio_mouse_task_duration_sec = atof(val);
            } else if (strcmp(key, "AIO_MOUSE_TASK_ZERO_SEC") == 0) {
                sys_config.aio_mouse_task_zero_sec = atof(val);
            } else if (strcmp(key, "AIO_MOUSE_TASK_FORCE_PEAK_N") == 0) {
                sys_config.aio_mouse_task_force_peak_n = atof(val);
            } else if (strcmp(key, "AIO_MOUSE_TASK_HOLD_FORCE_N") == 0) {
                sys_config.aio_mouse_task_hold_force_n = atof(val);
            } else if (strcmp(key, "AIO_MOUSE_TASK_TORQUE_LIMIT_NM") == 0) {
                sys_config.aio_mouse_task_torque_limit_nm = atof(val);
            } else if (strcmp(key, "AIO_VOLTAGE_PAIR_COUNT") == 0) {
                sys_config.aio_voltage_pair_count = atoi(val);
                if (sys_config.aio_voltage_pair_count < 1) {
                    sys_config.aio_voltage_pair_count = 1;
                } else if (sys_config.aio_voltage_pair_count > AIO_VOLTAGE_PAIR_MAX) {
                    sys_config.aio_voltage_pair_count = AIO_VOLTAGE_PAIR_MAX;
                }
            } else if (strncmp(key, "AIO_VOLTAGE_PAIR_", 17) == 0) {
                int pair_idx = atoi(key + 17);
                double upper_v = 0.0;
                double lower_v = 0.0;
                if (pair_idx >= 0 && pair_idx < AIO_VOLTAGE_PAIR_MAX &&
                    sscanf(val, "%lf,%lf", &upper_v, &lower_v) == 2) {
                    sys_config.aio_voltage_pair_upper[pair_idx] = upper_v;
                    sys_config.aio_voltage_pair_lower[pair_idx] = lower_v;
                }
            } else if (strcmp(key, "AIO_VOLTAGE_START_SEC") == 0) {
                sys_config.aio_voltage_start_sec = atof(val);
            } else if (strcmp(key, "AIO_VOLTAGE_RAMP_SEC") == 0) {
                sys_config.aio_voltage_ramp_sec = atof(val);
            } else if (strcmp(key, "AIO_VOLTAGE_HOLD_SEC") == 0) {
                sys_config.aio_voltage_hold_sec = atof(val);
            } else if (strcmp(key, "AIO_VOLTAGE_ZERO_SEC") == 0) {
                sys_config.aio_voltage_zero_sec = atof(val);
            } else if (strcmp(key, "AIO_VOLTAGE_TARE_START_SEC") == 0) {
                sys_config.aio_voltage_tare_start_sec = atof(val);
            } else if (strcmp(key, "AIO_VOLTAGE_TARE_END_SEC") == 0) {
                sys_config.aio_voltage_tare_end_sec = atof(val);
            }
        }
    }

    fclose(fp);
#if APP_CONFIG_FORCE_MOUSE_TASK_MODE
    force_mouse_task_defaults();
    printf("[Config] Compiled override: AIO_TEST_MODE=MOUSE_TASK\n");
#endif
    return 0;
}
