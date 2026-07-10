#ifndef CONTROL_PARAMS_H
#define CONTROL_PARAMS_H

#include "vec2.h"

/* =================================================================
 * MODULE: Control Parameters Definition
 * =================================================================
 * Overview:
 * Defines the data structures for "Dynamic Control".
 * ================================================================= */

/* =================================================================
 *  ControlParams
 * =================================================================
 */
typedef struct {
    /* -----------------------------------------------------------
     * 1. Full Impedance Matrix (The Physics)
     * Defines the 2x2 Stiffness (K) and Damping (B) matrices.
     * F = K * x + B * v
     * ----------------------------------------------------------- */
    double K11, K12, K21, K22;
    double B11, B12, B21, B22;
    double K_base;
    double B_base;

    /* -----------------------------------------------------------
     * 2. Geometry Targets (The Map)
     * Defines key reference points for the force fields.
     * ----------------------------------------------------------- */
    double start_x, start_y;             /* start for Point Dynamics */
    double target_x, target_y;             /* Target for Point Dynamics */
    double channel_end_x, channel_end_y; /* End point for Channel */
    double channel_start_x, channel_start_y; /* Start point for Channel */

    /* -----------------------------------------------------------
     * 3. Logic & State (The Switch)
     * ----------------------------------------------------------- */
    int applied_field;    /* 0=Idle, 1=Matrix, 2=Channel */
    int Saturated_switch;       /* 0=Raw(Linear), 1=Safe(Saturated) */
    int reward_switch;
    
    /* Signals for task synchronization */
    double reward_for_mouse;
    double start_signal;
    double end_signal;

} ControlParams;

/* =================================================================
 * Function Prototypes
 * ================================================================= */

/* * Function: control_params_init_defaults
 * -----------------------------------------------------------------
 * Populates the ControlParams structure with safe default values
 * to prevent undefined behavior at startup.
 */
void control_params_init_defaults(ControlParams *p);

#endif /* CONTROL_PARAMS_H */
