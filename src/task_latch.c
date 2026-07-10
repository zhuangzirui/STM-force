#include "task_latch.h"
#include <math.h>

/*
 * Initialize the latch structure.
 */
void task_latch_init(TaskLatch *t, double init_end_x, double init_end_y) {
    t->latched_x = init_end_x;
    t->latched_y = init_end_y;
    t->previous_end_signal = 0.0;
    t->is_latched = 0;
}

/*
 * [Logic Explanation: "Rising Edge Detection"]
 * * Objective: Freeze position exactly when the signal switches ON.
 *
 * * Timeline:
 * Signal:    0     0     1     1     1     0
 * Previous:  0     0     0     1     1     1
 * Logic:    ---   ---   [!!!] ---   ---   ---
 * ^
 * "Rising Edge! Latch Position Now!"
 */
void task_end_position_latch_update(TaskLatch *t,
                                    double end_signal,
                                    double pos_x, double pos_y)
{
    /* 1. Convert double signal to boolean (Threshold > 0.5) */
    /* This is safer than using "== 1.0" for floating point numbers */
    int current_high = (end_signal > 0.5);
    int prev_high    = (t->previous_end_signal > 0.5);

    /* 2. Check for Rising Edge (Low -> High) */
    if (current_high && !prev_high) {
        /* Just switched ON: Capture the current position */
        t->latched_x = pos_x;
        t->latched_y = pos_y;
        t->is_latched = 1;
    }
    /* 3. Check for Falling Edge (High -> Low) - Optional Reset */
    else if (!current_high && prev_high) {
        /* Just switched OFF: Release the latch */
        t->is_latched = 0;
    }

    /* 4. Save current signal for the next loop */
    t->previous_end_signal = end_signal;
}

/*
 * [Logic: Apply the Hold]
 * If the latch is active (is_latched == 1), we ignore the target sent by Python
 * and force the target to stay at the latched position.
 */
void task_apply_end_hold_target(double end_signal,
                                const TaskLatch *t,
                                double *target_x, double *target_y)
{
    /* Only override if signal is high AND we have successfully latched */
    if ((end_signal > 0.5) && (t->is_latched == 1)) {
        *target_x = t->latched_x;
        *target_y = t->latched_y;
    }
}

/* * [NOTE]
 * task_watchdog_expired has been moved to 'src/timing.c'
 * and 'include/timing.h' to prevent code duplication.
 */
