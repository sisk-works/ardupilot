#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#include <stdint.h>

#if HAL_LINUX_RT_STATS_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/ExpandingString.h>

#include <AP_Rust/ap-linux-rust/ap_linux_rust.h>
#include "Semaphores.h"

namespace Linux {

/*
  statistics of the real-time loops for the log and for @SYS/timers.txt, and a
  sign of life of the main loop for a watchdog program.

  The real-time threads only change atomic counters. All files and sockets are
  used in the IO thread, with the exception of the sign of life, which the main
  loop writes into shared memory.
 */
class RTStats {
public:
    CLASS_NO_COPY(RTStats);
    RTStats() {}

    static RTStats &get() { return singleton; }

    // call it before the first run of the main loop
    void init();

    // call it after each run of the main loop
    void main_loop_ran();

    // text for @SYS/timers.txt
    void timer_info(ExpandingString &str);

private:
    static RTStats singleton;

    // 1Hz statistics and the messages to the service manager
    void io_update();
    void write_log();
    void open_heartbeat();
    void notify(const char *text);

    struct Loop {
        ap_rt_report last;      // of the last second
        uint32_t late_max_us;   // since the start
        uint32_t run_max_us;
        uint32_t skipped;
    } loops[AP_RT_NUM_LOOPS];
    Semaphore sem;

    ap_beat beat;
    uint8_t *heartbeat;
    uint64_t last_main_us;
    // runs of the main loop that were in time
    std::atomic<uint32_t> runs_in_time;

    uint32_t last_report_ms;
    uint32_t last_notify_ms;
    uint32_t notified_runs;
    bool notified_ready;

    // page faults when the main loop started
    long start_minor_faults;
    long start_major_faults;
    uint32_t minor_faults;
    uint32_t major_faults;
    uint32_t resident_kB;
};

}

#endif  // HAL_LINUX_RT_STATS_ENABLED

namespace Linux {

/*
  one run of a loop: how late it was, how long it ran, and the periods that
  were lost before it
 */
static inline void rt_record(int8_t loop, uint32_t late_us, uint32_t run_us, uint32_t skipped)
{
#if HAL_LINUX_RT_STATS_ENABLED
    if (loop >= 0) {
        ap_rt_record(loop, late_us, run_us, skipped);
    }
#endif
}

}
