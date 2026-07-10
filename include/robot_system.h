#ifndef ROBOT_SYSTEM_H
#define ROBOT_SYSTEM_H

#include <stdint.h>
#include <time.h>
#include "MyRio.h"
#include "app_config.h"
#include "myRIO_dio.h"
#include "myRIO_aio.h"
#include "udp_io.h"
#include "task_latch.h"
#include "control_params.h"
#include "kf_online.h"
#include "kf_onlinebackup.h"
/* =================================================================
 * MODULE: Robot System Context
 * =================================================================
 * Overview:
 * This header defines the "RobotSystem" structure
 * * It encapsulates:
 * 1. Hardware Resources (myRio handles, IO mappings)
 * 2. Communication Buffers (UDP)
 * 3. Robot State (Position, Velocity, Forces)
 * 4. Sub-module States (Kalman Filter)
 * ================================================================= */

typedef struct {
    /* =================================================================
     * SECTION 1: Hardware & Communication Resources
     * ================================================================= */
    myRIODio dio;            /* Digital I/O Handle (Encoders, Triggers) */
    myRIOAio aio;            /* Analog I/O Handle (Motors, Force Sensors) */
    UdpIo    udp;            /* UDP Socket Manager */
    NiFpga_Status fpga_status; /* Global FPGA Status Register */

    /* =================================================================
     * SECTION 2: Control Inputs (From Python)
     * ================================================================= */
    ControlParams ctrl_params;   /* Parsed control parameters (PID, Targets) */
    double py_raw[PY_PACKET_N];  /* Raw buffer for incoming UDP packets */
    int rx_valid;                /* Flag: 1 if at least one packet received */

    /* =================================================================
     * SECTION 3: Logic Sub-Modules
     * ================================================================= */
    TaskLatch latch;             /* Position Latch Logic (for Hold Task) */
    KFSystem  kf_sys;            /* Kalman Filter State Container */
    KFSystem_B  kf_sys_backup;
    /* =================================================================
     * SECTION 4: Robot State Variables (Real-time)
     * ================================================================= */
    
    /* --- Joint Space State --- */
    double upper_deg;            /* Joint 1 Angle (deg) [Calibrated & Filtered] */
    double lower_deg;            /* Joint 2 Angle (deg) [Calibrated & Filtered] */
    double upper_deg_s;          /* Joint 1 Velocity (deg/s) */
    double lower_deg_s;          /* Joint 2 Velocity (deg/s) */
    
    /* --- Task Space State (Cartesian) --- */
    double pos_x;                /* End-effector X position (m) */
    double pos_y;                /* End-effector Y position (m) */
    double vel_x;                /* End-effector X velocity (m/s) */
    double vel_y;                /* End-effector Y velocity (m/s) */
    
    /* --- Dynamics & Actuation --- */
    double fx;                   /* Desired Force X (N) - Calculated by Model */
    double fy;                   /* Desired Force Y (N) - Calculated by Model */
    double sensor_fx;            /* Measured Force X (N) - From Sensor */
    double sensor_fy;            /* Measured Force Y (N) - From Sensor */
    
    double tau_u;                /* Joint 1 Torque (Nm) */
    double tau_l;                /* Joint 2 Torque (Nm) */
    double volt_u;               /* Motor 1 Voltage (V) - Output to DAC */
    double volt_l;               /* Motor 2 Voltage (V) - Output to DAC */

    /* =================================================================
     * SECTION 5: System Timing & Diagnostics
     * ================================================================= */
    int loop_count;              /* Main loop iteration counter */
    int count_too_late;          /* Real-time deadline miss counter */
    int sec_gate;                /* Gate flag for 1Hz debug printing */
    int button_counter;          /* Debug button counter */

    time_t total_start_sec;      /* Timestamp of system start */
    uint64_t last_rx_abs_ns;     /* Timestamp of last UDP packet (Watchdog) */

} RobotSystem;


/* =================================================================
 * SECTION 6: API Function Prototypes
 * ================================================================= */

/* * Function: robot_system_init
 * -----------------------------------------------------------------
 * Purpose:
 * Allocates resources, loads configuration, and initializes hardware
 * handles. This must be called before the control loop starts.
 * * Returns: 0 on success, -1 on failure.
 */
int robot_system_init(RobotSystem *sys);

/* * Function: robot_system_start_align
 * -----------------------------------------------------------------
 * Purpose:
 * Synchronizes the software state variables (pos_x, latch) with the
 * physical robot configuration BEFORE the loop starts.
 * * Logic:
 * 1. Reads Encoders -> 2. Applies Bias -> 3. Computes Kinematics
 * 4. Overwrites Latch Initial State.
 */
void robot_system_start_align(RobotSystem *sys);

/* * Function: robot_system_close
 * -----------------------------------------------------------------
 * Purpose:
 * Safe shutdown sequence. Zeroes motor voltages and closes FPGA/UDP sessions.
 */
void robot_system_close(RobotSystem *sys);

#endif /* ROBOT_SYSTEM_H */
