#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* =================================================================
 * SECTION 1: COMPILE-TIME CONSTANTS (Macros)
 * =================================================================
 * Global constants fixed at build time.
 * ================================================================= */
#define SEND_SIZE_MAX 512   /* Max UDP packet size (bytes) */
#define DIO_AB_BITS   16    /* Digital I/O Width for Port A/B */
#define DIO_C_BITS    8     /* Digital I/O Width for Port C */
#define PY_PACKET_N   26    /* Expected Python packet size (doubles) */
#define AIO_FORCE_PAIR_MAX 64
#define AIO_VOLTAGE_PAIR_MAX 32
#define AIO_TORQUE_PAIR_MAX 64

#define AIO_TEST_MODE_FORCE_SEQUENCE 0
#define AIO_TEST_MODE_VOLTAGE_SWEEP  1
#define AIO_TEST_MODE_TORQUE_SEQUENCE 2
#define AIO_TEST_MODE_MOUSE_TASK      3

/* =================================================================
 * SECTION 2: Sub-Structures
 * ================================================================= */

/* * Calibration
 * -----------------------------------------------------------------
 * Container for sensor calibration data.
 */
typedef struct {
    double upper_bias_deg;
    double lower_bias_deg;
    double upper_rightedge_deg;
    double lower_rightedge_deg;
} Calibration;

/* =================================================================
 * SECTION 3: Main Configuration Structure
 * ================================================================= */

/* * SystemConfig
 * -----------------------------------------------------------------
 * Purpose:
 * The master container for all hardware-related settings.
 * Data Flow: config.txt -> app_config_load() -> Global Instance
 */
typedef struct {
    /* -----------------------------------------------------------
     * 1. Network Configuration
     * ----------------------------------------------------------- */
    char server_send_ip[32];      /* Target IP (Python PC) */
    int server_send_port;         /* Target Port */
    char server_listen_ip[32];    /* Local IP (Robot) */
    int server_listen_port;       /* Local Port */

    /* -----------------------------------------------------------
     * 2. Timing & Scheduling
     * ----------------------------------------------------------- */
    uint64_t loop_period_ns;      /* Main control loop period (ns) */
    /* * Network Task Downsampling (Execution Ratios)
    * These values determine "How many main loops to wait" before running network tasks.
    */
    int rx_update_div;            /* Network RX(Receive) frequency divider, Check for new commands every N loops*/
    int tx_div;                   /* Network TX(Transmit) frequency divider,Send status data every N loops */

    /* -----------------------------------------------------------
     * 3. Hardware Physical Constants
     * ----------------------------------------------------------- */
    double motor_gear_ratio;      /* e.g., 35.9 */
    double motor_torque_constant; /* N*m/A */
    double motor_driver_gain;     /* Driver internal gain */
    double link_length_m;         /* Robot arm link length */

    /* -----------------------------------------------------------
     * 4. Safety Limits
     * ----------------------------------------------------------- */
    double ao_safety_limit_v;     /* Analog Output Voltage Limit */
    int watchdog_timeout_ms;      /* Safety shutdown timeout */

    /* -----------------------------------------------------------
     * 5. Sensor Calibration
     * ----------------------------------------------------------- */
    Calibration calib;            /* Nested calibration struct */

    /* -----------------------------------------------------------
     * 6. Filter Tuning (Defaults)
     * ----------------------------------------------------------- */
    double kf_default_r_var;      /* Kalman Filter Measurement Noise */
    double kf_default_q_acc;      /* Kalman Filter Process Noise */
    /* -----------------------------------------------------------
     * 7. water pumps setting
     * ----------------------------------------------------------- */
    int pulse_sw;                /* switch of the pulse */
    double water_per_pulse;      /* amount of the water per pulse */
    double water_per_min;       /* amount of the water per minute*/

    /* -----------------------------------------------------------
     * 8. AIO force-test settings
     * ----------------------------------------------------------- */
    int aio_force_pair_count;
    double aio_force_pair_x[AIO_FORCE_PAIR_MAX];
    double aio_force_pair_y[AIO_FORCE_PAIR_MAX];
    double aio_force_limit_n;
    double aio_force_start_sec;
    double aio_force_ramp_sec;
    double aio_force_hold_sec;
    double aio_force_zero_sec;
    double aio_force_tare_start_sec;
    double aio_force_tare_end_sec;

    /* -----------------------------------------------------------
     * 9. AIO direct voltage-sweep settings
     * ----------------------------------------------------------- */
    int aio_test_mode;
    int aio_voltage_pair_count;
    double aio_voltage_pair_upper[AIO_VOLTAGE_PAIR_MAX];
    double aio_voltage_pair_lower[AIO_VOLTAGE_PAIR_MAX];
    double aio_voltage_start_sec;
    double aio_voltage_ramp_sec;
    double aio_voltage_hold_sec;
    double aio_voltage_zero_sec;
    double aio_voltage_tare_start_sec;
    double aio_voltage_tare_end_sec;

    /* -----------------------------------------------------------
     * 10. Force Sensor Factory Initial Imbalance
     * ----------------------------------------------------------- */
    double force_sensor_init_fx_strain_ue;   /* microstrain */
    double force_sensor_init_fy_strain_ue;   /* microstrain */
    double force_sensor_init_fz_strain_ue;   /* microstrain, kept for 3-axis record */
    double force_sensor_init_fx_mv_per_v;    /* mV/V */
    double force_sensor_init_fy_mv_per_v;    /* mV/V */
    double force_sensor_init_fz_mv_per_v;    /* mV/V */

    /* -----------------------------------------------------------
     * 11. AIO direct torque-sequence settings
     * ----------------------------------------------------------- */
    int aio_torque_pair_count;
    double aio_torque_pair_upper[AIO_TORQUE_PAIR_MAX];
    double aio_torque_pair_lower[AIO_TORQUE_PAIR_MAX];
    double aio_torque_limit_nm;

    /* -----------------------------------------------------------
     * 12. Representative mouse-task trajectory settings
     * ----------------------------------------------------------- */
    double aio_mouse_task_duration_sec;
    double aio_mouse_task_zero_sec;
    double aio_mouse_task_force_peak_n;
    double aio_mouse_task_hold_force_n;
    double aio_mouse_task_torque_limit_nm;

} SystemConfig;

/* =================================================================
 * SECTION 4: Global Access & API
 * ================================================================= */

/* Global System Configuration Instance (Defined in app_config.c) */
extern SystemConfig sys_config;

/* * Function: app_config_load
 * -----------------------------------------------------------------
 * Loads parameters from a text file into the global sys_config.
 * Returns: 0 on success, -1 on failure.
 */
int app_config_load(const char *filename);

#endif /* APP_CONFIG_H */
