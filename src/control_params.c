#include "control_params.h"
#include <string.h>

/* =================================================================
 * MODULE: Control Parameters Initialization
 * =================================================================
 * Overview:
 * Implements the initialization logic for dynamic control parameters.
 * ================================================================= */

/* * Function: control_params_init_defaults
 * -----------------------------------------------------------------
 * * * Default Behavior:
 * - Mode: Channel Field (ID 2)
 * - State: Raw Mode (0)
 * - Stiffness: Moderate (200 N/m)
 * - Damping: Moderate (20 Ns/m)
 */
void control_params_init_defaults(ControlParams *p) {
    /* 1. Clear memory to ensure no garbage data */
    memset(p, 0, sizeof(ControlParams));

    /* -----------------------------------------------------------
     * 2. Set Default Impedance Matrix
     * ----------------------------------------------------------- */
    // Stiffness Matrix (Diagonal dominant)
    p->K11 = 100.0;
    p->K12 = 0.0;   // No Position Coupling
    p->K21 = 0.0;   // No Position Coupling
    p->K22 = 100.0;

    p->K_base = 100.0;
    p->B_base = -0.5;

    // Damping Matrix (Diagonal dominant, negative for stability)
    p->B11 = -1.0;
    p->B12 = 0.0;   // No Curl/Rotation
    p->B21 = 0.0;   // No Curl/Rotation
    p->B22 = -1.0;
    
    /* -----------------------------------------------------------
     * 3. Set Default Geometry
     * ----------------------------------------------------------- */
    // Point Dynamics Target
    p->start_x = 0.0;
    p->start_y = 0.04;
    p->target_x = 0.0;
	p->target_y = 0.08;
    
    // Channel Geometry
    p->channel_start_x = 0.0;
    p->channel_start_y = 0.0;
    p->channel_end_x   = 0.0;
    p->channel_end_y   = 0.15;

    /* -----------------------------------------------------------
     * 4. Set Logic Defaults
     * ----------------------------------------------------------- */
    p->applied_field = 1; // Default to Channel Field
    p->Saturated_switch = 1;    // Default to Raw (Linear) Mode
    
    p->reward_for_mouse = 0.0;
    p->reward_switch = 0;
    p->start_signal = 0.0;
    p->end_signal = 0.0;
}
