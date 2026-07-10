#ifndef TIMING_H
#define TIMING_H

#include <stdint.h>
#include <time.h> /* needed for time_t */

/* * Convert (sec, nsec) to a single 64-bit nanosecond timestamp.
 * Useful for calculating time differences.
 */
static inline uint64_t abs_time_ns(time_t s, uint64_t ns) {
    return (uint64_t)s * 1000000000ULL + ns;
}

/* Wrapper for clock_gettime.
 * Populates seconds and nanoseconds with the current monotonic/realtime clock.
 */
void get_time_now(time_t *sec, uint64_t *nsec);

/* * Spin-wait loop to ensure the control loop runs at a fixed period.
 */
void pace_to_period_ns(uint64_t period_ns,
                       time_t start_sec, uint64_t start_nsec,
                       time_t *end_sec, uint64_t *end_nsec,
                       int *late_counter);

/* * Check if the watchdog timer has expired.
 */
int task_watchdog_expired(uint64_t now_abs_ns, uint64_t last_rx_abs_ns);

#endif /* TIMING_H */
