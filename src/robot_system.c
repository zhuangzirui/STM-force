#include "robot_system.h"
#include "kinematics2link.h" /* Required for start alignment kinematics */
#include <string.h>
#include <stdio.h>

/* =================================================================
 * MODULE: Robot System Implementation
 * ================================================================= */

/* * Function: robot_system_init
 * -----------------------------------------------------------------
 * Logic:
 * 1. Zero-init memory.
 * 2. Load "config.txt" into global sys_config.
 * 3. Initialize logic modules (KF, Latch, ControlParams).
 * 4. Initialize Hardware Mappings (DIO, AIO).
 * 5. Open myRio Session.
 * 6. Create UDP Sockets.
 */
int robot_system_init(RobotSystem *sys) {
    /* 1. Clear memory safely */
    memset(sys, 0, sizeof(RobotSystem));

    /* 2. Load Configuration */
    if (app_config_load("config.txt") != 0) {
        printf("[System] CRITICAL: Failed to load config.txt\n");
        return -1;
    }

    /* 3. Initialize Sub-Modules with defaults */
    control_params_init_defaults(&sys->ctrl_params);
    kf_system_init(&sys->kf_sys);
    
    /* 4. Initialize Hardware Mappings */
    myRIO_dio_init_mapping(&sys->dio);
    myRIO_aio_init(&sys->aio);

    /* 5. Open MyRIO FPGA Session */
    sys->fpga_status = MyRio_Open();
    if (MyRio_IsNotSuccess(sys->fpga_status)) {
        printf("[System] CRITICAL: Failed to open MyRIO FPGA Session!\n");
        return -1; /* Return generic error code, status is in sys->fpga_status */
    }

    /* 6. Initialize UDP Network Interface */
    if (udp_io_init(&sys->udp) != 0) {
        printf("[System] CRITICAL: Failed to initialize UDP!\n");
        MyRio_Close(); /* Ensure FPGA is closed before exit */
        return -1;
    }

    /* Set a safe default Y position just in case alignment fails */
    sys->pos_y = 0.04;

    printf("[System] Initialization Complete. Resources Ready.\n");
    return 0;
}

/* * Function: robot_system_start_align
 * -----------------------------------------------------------------
 * Purpose:
 * Prevents "Startup Jump" by syncing internal state with reality.
 * * Logic:
 * Instead of assuming the robot is at (0,0), we:
 * 1. Read the actual encoder values.
 * 2. Calculate the actual Cartesian position (Forward Kinematics).
 * 3. Force the "Latch" logic to lock onto THIS position.
 */
void robot_system_start_align(RobotSystem *sys) {
    printf("[System] Aligning software state with physical robot...\n");

    /* 1. Read Hardware (Acquire raw angles) */
    /* Note: We use the stable read function to ensure valid data */
    myRIO_dio_read_encoders_stable(&sys->dio, &sys->upper_deg, &sys->lower_deg);

    /* 2. Apply Calibration (Raw -> Physical Degrees) */
    apply_angle_bias_and_wrap(&sys->upper_deg, &sys->lower_deg,
                              sys_config.calib.upper_bias_deg,
                              sys_config.calib.lower_bias_deg,
                              sys_config.calib.upper_rightedge_deg,
                              sys_config.calib.lower_rightedge_deg);

    /* 3. Compute Initial Kinematics */
    /* Assumption: Robot is stationary at startup, so velocity = 0.0 */
    compute_kinematics_2link(sys->upper_deg, sys->lower_deg,
                             0.0, 0.0,
                             sys_config.link_length_m,
                             &sys->pos_x, &sys->pos_y,
                             &sys->vel_x, &sys->vel_y);

    /* 4. Overwrite Latch State */
    /* Critical: If the user activates "Hold Mode" immediately,
     * it will hold HERE, not at an arbitrary default. */
    task_latch_init(&sys->latch, sys->pos_x, sys->pos_y);
    
    /* (Optional) Sync Control Params start point to current position */
    // sys->ctrl_params.start_x = sys->pos_x;
    // sys->ctrl_params.start_y = sys->pos_y;

    printf("[System] Alignment Done.\n");
    printf("         -> Joint Angles: (%.2f, %.2f)\n", sys->upper_deg, sys->lower_deg);
    printf("         -> Cartesian Pos: (%.4f, %.4f)\n", sys->pos_x, sys->pos_y);
}

/* * Function: robot_system_close
 * -----------------------------------------------------------------
 * Purpose:
 * Clean up resources and ensure the robot is in a safe state.
 */
void robot_system_close(RobotSystem *sys) {
    /* 1. Safety First: Disable Motor Output */
    myRIO_aio_write_volts(&sys->aio, 0.0, 0.0);
    
    printf("\n[System] Shutdown Sequence Initiated.\n");
    printf("[System] Performance Report:\n");
    printf("         -> Total Loops: %d\n", sys->loop_count);
    printf("         -> Late Loops:  %d\n", sys->count_too_late);

    /* 2. Close Communication & Hardware Handles */
    udp_io_close(&sys->udp);
    MyRio_Close();
    
    printf("[System] Shutdown Complete.\n");
}
