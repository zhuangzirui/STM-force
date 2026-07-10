#include "timing.h"
#include "app_config.h"
#include <time.h>
#include <stdio.h>

/* Implementation of the time wrapper */
void get_time_now(time_t *sec, uint64_t *nsec) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);

    if (sec)  *sec  = ts.tv_sec;
    if (nsec) *nsec = (uint64_t)ts.tv_nsec;
}

void pace_to_period_ns(uint64_t period_ns,
                       time_t start_sec, uint64_t start_nsec,
                       time_t *end_sec, uint64_t *end_nsec,
                       int *late_counter)
{
    struct timespec ts;
    uint64_t now_ns, start_abs_ns, target_abs_ns;

    start_abs_ns = abs_time_ns(start_sec, start_nsec);
    target_abs_ns = start_abs_ns + period_ns;

    /* Spin loop */
    while (1) {
        clock_gettime(CLOCK_REALTIME, &ts);
        now_ns = abs_time_ns(ts.tv_sec, (uint64_t)ts.tv_nsec);

        if (now_ns >= target_abs_ns) {
            /* Update end time output */
            if (end_sec) *end_sec = ts.tv_sec;
            if (end_nsec) *end_nsec = (uint64_t)ts.tv_nsec;
            break;
        }
    }

    /* Check if we were too late (overrun by > 10%) */
    if ((now_ns - target_abs_ns) > (period_ns / 10)) {
        if (late_counter) (*late_counter)++;
    }
}

int task_watchdog_expired(uint64_t now_abs_ns, uint64_t last_rx_abs_ns) {
    uint64_t diff = now_abs_ns - last_rx_abs_ns;
    uint64_t limit = (uint64_t)sys_config.watchdog_timeout_ms * 1000000ULL;
    return (diff > limit);
}
