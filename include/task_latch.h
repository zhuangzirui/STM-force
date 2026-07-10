#ifndef TASK_LATCH_H
#define TASK_LATCH_H

#include <stdint.h>
#include "app_config.h"

/*
 * Structure: TaskLatch
 * Manages the "End-of-Trial Position Freeze" logic.
 */
typedef struct {
    /* Used to detect the Rising Edge (0 -> 1) of the signal */
    double previous_end_signal;

    /* The coordinate to freeze at */
    double latched_x;
    double latched_y;

    /* Status flag: 1 = Robot is currently frozen/holding position */
    int is_latched;
} TaskLatch;

/* Initialize the latch logic */
void task_latch_init(TaskLatch *t, double init_end_x, double init_end_y);

/* * Check if the end_signal has just turned ON (Rising Edge).
 * If yes, save current position and set is_latched = 1.
 */
void task_end_position_latch_update(TaskLatch *t,
                                    double end_signal,
                                    double pos_x, double pos_y);

/*
 * If is_latched is 1, overwrite the target_x/y with the frozen coordinates.
 * This effectively holds the robot in place.
 */
void task_apply_end_hold_target(double end_signal,
                                const TaskLatch *t,
                                double *target_x, double *target_y);


#endif /* TASK_LATCH_H */
