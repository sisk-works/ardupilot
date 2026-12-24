#include <AP_HAL/AP_HAL.h>

#if HAL_LINUX_RT_STATS_ENABLED

#include "RTStats.h"

#include <errno.h>
#include <fcntl.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>

// the watchdog program reads this file
#ifndef HAL_LINUX_HEARTBEAT_PATH
#define HAL_LINUX_HEARTBEAT_PATH "/run/ardupilot/heartbeat"
#endif

extern const AP_HAL::HAL &hal;

using namespace Linux;

RTStats RTStats::singleton;

static const char *loop_names[] = {
    "main", "timer", "uart", "rcin", "io", "sensors", "iolink", "spi",
};
static_assert(ARRAY_SIZE(loop_names) == AP_RT_NUM_LOOPS, "each loop needs a name");

void RTStats::init()
{
    if (!ap_rust_abi_ok()) {
        AP_HAL::panic("ap_linux_rust.h does not belong to this library");
    }
    ap_beat_init(&beat);
    open_heartbeat();

    struct rusage ru {};
    getrusage(RUSAGE_SELF, &ru);
    start_minor_faults = ru.ru_minflt;
    start_major_faults = ru.ru_majflt;

    hal.scheduler->register_io_process(FUNCTOR_BIND_MEMBER(&RTStats::io_update, void));
}

/*
  the file is shared memory in a RAM file system, so a write to it can not
  wait for a disk
 */
void RTStats::open_heartbeat()
{
    const char *path = getenv("AP_HEARTBEAT_PATH");
    if (path == nullptr) {
        path = HAL_LINUX_HEARTBEAT_PATH;
    }
    const int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, "No heartbeat file %s: %s\n", path, strerror(errno));
        return;
    }
    if (ftruncate(fd, AP_BEAT_LEN) == 0) {
        void *p = mmap(nullptr, AP_BEAT_LEN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (p != MAP_FAILED) {
            heartbeat = (uint8_t *)p;
            memset(heartbeat, 0, AP_BEAT_LEN);
        }
    }
    close(fd);
}

void RTStats::main_loop_ran()
{
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    const uint64_t now_ns = ts.tv_sec * 1000000000ULL + ts.tv_nsec;
    const uint64_t now_us = AP_HAL::micros64();

    uint8_t bytes[AP_BEAT_LEN];
    if (ap_beat_tick(&beat, now_us, now_ns, getpid(), hal.util->get_soft_armed(), &bytes)) {
        runs_in_time++;
        if (heartbeat != nullptr) {
            memcpy(heartbeat, bytes, sizeof(bytes));
        }
    }

    if (last_main_us != 0) {
        const uint32_t interval = now_us - last_main_us;
        AP_Scheduler *scheduler = AP_Scheduler::get_singleton();
        uint32_t late = 0;
        if (scheduler != nullptr) {
            const uint32_t period = scheduler->get_loop_period_us();
            late = interval > period ? interval - period : 0;
        }
        rt_record(AP_RT_MAIN, late, interval, 0);
    }
    last_main_us = now_us;
}

/*
  one message to the service manager, see sd_notify(3)
 */
void RTStats::notify(const char *text)
{
    const char *path = getenv("NOTIFY_SOCKET");
    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    if (path == nullptr || strlen(path) < 2 || strlen(path) >= sizeof(addr.sun_path)) {
        return;
    }
    const size_t len = strlen(path);
    memcpy(addr.sun_path, path, len);
    if (path[0] == '@') {
        // name without a file
        addr.sun_path[0] = 0;
    }
    const int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        return;
    }
    IGNORE_RETURN(sendto(fd, text, strlen(text), MSG_DONTWAIT | MSG_NOSIGNAL,
                         (const struct sockaddr *)&addr, offsetof(struct sockaddr_un, sun_path) + len));
    close(fd);
}

void RTStats::io_update()
{
    const uint32_t now_ms = AP_HAL::millis();

    if (now_ms - last_notify_ms >= 200) {
        last_notify_ms = now_ms;
        const uint32_t runs = runs_in_time;
        if (runs != notified_runs) {
            notified_runs = runs;
            notify(notified_ready ? "WATCHDOG=1" : "READY=1\nWATCHDOG=1");
            notified_ready = true;
        }
    }

    if (now_ms - last_report_ms < 1000) {
        return;
    }
    last_report_ms = now_ms;

    struct rusage ru {};
    getrusage(RUSAGE_SELF, &ru);
    uint32_t rss_kB = 0;
    FILE *f = fopen("/proc/self/statm", "re");
    if (f != nullptr) {
        unsigned long size = 0, resident = 0;
        if (fscanf(f, "%lu %lu", &size, &resident) == 2) {
            rss_kB = resident * (sysconf(_SC_PAGESIZE) / 1024);
        }
        fclose(f);
    }

    {
        WITH_SEMAPHORE(sem);
        for (uint8_t i=0; i<ARRAY_SIZE(loops); i++) {
            Loop &loop = loops[i];
            ap_rt_take(i, &loop.last);
            loop.late_max_us = MAX(loop.late_max_us, loop.last.late_max_us);
            loop.run_max_us = MAX(loop.run_max_us, loop.last.run_max_us);
            loop.skipped += loop.last.skipped;
        }
        minor_faults = ru.ru_minflt - start_minor_faults;
        major_faults = ru.ru_majflt - start_major_faults;
        resident_kB = rss_kB;
    }
    write_log();
}

void RTStats::write_log()
{
#if HAL_LOGGING_ENABLED
    // only this thread changes the values
    const uint64_t now_us = AP_HAL::micros64();
    for (uint8_t i=0; i<ARRAY_SIZE(loops); i++) {
        const ap_rt_report &r = loops[i].last;
        if (r.runs == 0) {
            continue;
        }
// @LoggerMessage: RTL
// @Description: Timing of the real-time loops of a Linux board, one message for each loop and second
// @Field: TimeUS: Time since system startup
// @Field: Id: Loop: 0 main, 1 timer, 2 UART, 3 RC input, 4 IO, 5 sensors, 6 link to the IO processor, 7 SPI transfer
// @Field: N: Number of runs
// @Field: LMax: Longest delay of a start
// @Field: LAvg: Mean delay of a start
// @Field: RMax: Longest run. For the main loop this includes the wait for the next sample
// @Field: Skip: Periods without a run
        AP::logger().WriteStreaming("RTL", "TimeUS,Id,N,LMax,LAvg,RMax,Skip", "s#-sss-", "F--FFF-", "QBIIIII",
                                    now_us, i, r.runs, r.late_max_us, r.late_mean_us, r.run_max_us, r.skipped);
    }
// @LoggerMessage: RTM
// @Description: Memory of the program on a Linux board
// @Field: TimeUS: Time since system startup
// @Field: Min: Page faults without disk access since the start of the main loop
// @Field: Maj: Page faults with disk access since the start of the main loop
// @Field: RSS: Resident memory in kB
    AP::logger().WriteStreaming("RTM", "TimeUS,Min,Maj,RSS", "s---", "F---", "QIII",
                                now_us, minor_faults, major_faults, resident_kB);
#endif  // HAL_LOGGING_ENABLED
}

void RTStats::timer_info(ExpandingString &str)
{
    str.printf("RTStatsV1\nloop           N   late max  late mean    run max   skipped | late since start: <20us  <50 <100 <200 <500 <1000 <2000 more\n");
    WITH_SEMAPHORE(sem);
    for (uint8_t i=0; i<ARRAY_SIZE(loops); i++) {
        const Loop &loop = loops[i];
        if (loop.last.runs == 0 && loop.run_max_us == 0) {
            continue;
        }
        str.printf("%-8s %7u %10u %10u %10u %9u |", loop_names[i], unsigned(loop.last.runs),
                   unsigned(loop.late_max_us), unsigned(loop.last.late_mean_us),
                   unsigned(loop.run_max_us), unsigned(loop.skipped));
        for (const auto n : loop.last.late_class) {
            str.printf(" %u", unsigned(n));
        }
        str.printf("\n");
    }
    str.printf("page faults since start: minor %u major %u\nresident memory: %u kB\n",
               unsigned(minor_faults), unsigned(major_faults), unsigned(resident_kB));
}

#endif  // HAL_LINUX_RT_STATS_ENABLED
