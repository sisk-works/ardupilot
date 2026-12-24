/*
  C interface of the Rust code of the Linux HAL.

  The caller gives the memory of each object and calls its init function one
  time before other threads use it. No function waits, uses the heap or keeps
  a pointer. A null pointer gives false or has no effect. The time is
  AP_HAL::micros64().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "../vesc-can-c/vesc_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
  link to the IO processor. The object ap_link is for all threads, the object
  ap_link_runner is for the link thread
 */
#define AP_LINK_FRAME_LEN 96

typedef struct { uint64_t words[128]; } ap_link;
typedef struct { uint64_t words[16]; } ap_link_runner;

// flags to the IO processor
enum ap_link_to_io {
    AP_LINK_ARMED              = 1U<<0,
    AP_LINK_OUTPUTS_ENABLED    = 1U<<1,
    AP_LINK_BACKUP_PERMITTED   = 1U<<2,
    AP_LINK_HEATER_ENABLE      = 1U<<3,
    // bit 4 is for ap_link_set_safety()
    AP_LINK_FLIGHT_TERMINATION = 1U<<5,
};

// flags from the IO processor
enum ap_link_from_io {
    AP_LINK_RC_VALID       = 1U<<0,
    AP_LINK_RC_FAILSAFE    = 1U<<1,
    AP_LINK_SAFETY_OFF     = 1U<<2,
    AP_LINK_BACKUP_ACTIVE  = 1U<<3,
    AP_LINK_IMU_GOOD       = 1U<<4,
    AP_LINK_BARO_GOOD      = 1U<<5,
    AP_LINK_WATCHDOG_RESET = 1U<<6,
    AP_LINK_CAN1_ERROR     = 1U<<7,
    AP_LINK_CAN2_ERROR     = 1U<<8,
};

typedef struct {
    uint16_t sequence;
    uint16_t last_good_sequence;
    uint16_t flags;
    uint8_t bad_frames;
    uint8_t param_index;
    float param_value;
    uint16_t rc_us[16];
    uint8_t rc_link_quality;        // 0 to 100, 255 = unknown
    int8_t imu_temperature_c;
    uint16_t main_input_10mv;
    uint16_t backup_input_10mv;
    uint16_t rail_5v_mv;
    uint16_t servo_rail_mv;
    uint32_t imu_time_us;           // clock of the IO processor
    int16_t gyro[3];                // 2000 deg/s full scale
    int16_t accel[3];               // 16 g full scale
    float baro_pa;
    int16_t baro_temperature_cc;    // 0.01 degrees C
    uint32_t uptime_ms;
} ap_link_data;

enum ap_link_sync {
    AP_LINK_SYNC_NO_TABLE,
    AP_LINK_SYNC_WORKING,
    AP_LINK_SYNC_READY,
    AP_LINK_SYNC_REFUSED,
    AP_LINK_SYNC_WRONG_VERSION,
};

typedef struct {
    bool good;                  // a new good frame came in the last 50ms
    bool heard;                 // the IO processor receives our frames
    bool backup_active;         // the last known value when the link is lost
    bool safety_off;            // the outputs are permitted. The last known value when the link is lost
    bool saved;                 // the parameters are in the flash of the IO processor
    uint8_t sync_state;         // enum ap_link_sync
    uint8_t sync_index;         // parameter that was refused
    uint32_t sent;
    uint32_t good_frames;
    uint32_t repeated;          // the IO processor stopped, only its SPI hardware answers
    uint32_t crc_errors;
    uint32_t no_frame;          // no magic or another version, for example all bits 0
    uint32_t silent;            // invalid frames, because the main loop stopped
} ap_link_status;

bool ap_link_init(ap_link *link, ap_link_runner *runner);
void ap_link_set_servo(const ap_link *link, uint8_t channel, uint16_t us);
void ap_link_set_rate(const ap_link *link, uint8_t group, uint16_t hz);
void ap_link_set_flags(const ap_link *link, uint16_t flags);
// off: the outputs are permitted. The switch of the IO processor can change it later
void ap_link_set_safety(const ap_link *link, bool off);
void ap_link_set_attitude(const ap_link *link, float w, float x, float y, float z);
// without this call for 100ms while armed the link sends no valid frame, and
// the IO processor takes control 50ms later
void ap_link_main_loop_ran(const ap_link *link, uint64_t now_us);
// parameters for the backup control. set gives false when the value is not
// permitted. commit writes them to the IO processor when one of them changed
bool ap_link_param_set(const ap_link *link, uint8_t index, float value);
void ap_link_param_commit(const ap_link *link);
// false when there is no data of the last 50ms
bool ap_link_read(const ap_link *link, uint64_t now_us, ap_link_data *out);
bool ap_link_get_status(const ap_link *link, uint64_t now_us, ap_link_status *out);
// for the link thread, each millisecond. accept gives true when there is new data
bool ap_link_prepare(const ap_link *link, ap_link_runner *runner, uint64_t now_us, uint8_t (*tx)[AP_LINK_FRAME_LEN]);
bool ap_link_accept(const ap_link *link, ap_link_runner *runner, uint64_t now_us, const uint8_t (*rx)[AP_LINK_FRAME_LEN]);

// local time of the samples of a sensor on the IO processor. For one thread
typedef struct { uint64_t words[4]; } ap_clock;

bool ap_clock_init(ap_clock *c);
// false when it is the same sample as before
bool ap_clock_sample(ap_clock *c, uint32_t stamp_us, uint64_t now_us, uint64_t *out);

/*
  motor commands. The main loop sets them, the CAN thread sends them
 */
typedef struct { uint64_t words[20]; } ap_motors;

enum ap_motors_link {
    AP_MOTORS_NO_IO_PROCESSOR,
    AP_MOTORS_LINK_GOOD,
    AP_MOTORS_BACKUP_ACTIVE,
    AP_MOTORS_LINK_LOST,
};

enum ap_motors_who {
    AP_MOTORS_WE_SEND,
    AP_MOTORS_BACKUP_SENDS,
    AP_MOTORS_WAIT,
};

bool ap_motors_init(ap_motors *m);
// mode is enum vesc_mode, scale is the full current or the full electrical rpm
void ap_motors_configure(const ap_motors *m, uint8_t mode, float scale, const uint8_t *ids, uint8_t count);
// throttle from -1 to 1. Without this call for 100ms the current is zero
void ap_motors_set(const ap_motors *m, const float *values, uint8_t count, bool armed, uint64_t now_us);
// each extended frame from another node
void ap_motors_on_frame(const ap_motors *m, uint32_t eid, uint64_t now_us);
uint8_t ap_motors_sender(const ap_motors *m, uint8_t link, uint64_t now_us);
bool ap_motors_frame(const ap_motors *m, uint8_t n, uint64_t now_us, vesc_frame *out);

/*
  statistics of the loops
 */
enum ap_rt_loop {
    AP_RT_MAIN,
    AP_RT_TIMER,
    AP_RT_UART,
    AP_RT_RCIN,
    AP_RT_IO,
    AP_RT_SENSORS,              // callbacks on the SPI and I2C buses
    AP_RT_LINK,
    AP_RT_SPI,                  // SPI transfers, run time only
    AP_RT_NUM_LOOPS,
};

typedef struct {
    uint32_t runs;
    uint32_t late_max_us;
    uint32_t late_mean_us;
    uint32_t run_max_us;
    uint32_t skipped;           // periods without a run
    uint32_t late_class[8];     // since the start: late by less than 20, 50, 100, 200, 500, 1000, 2000us, and more
} ap_rt_report;

void ap_rt_record(uint8_t loop, uint32_t late_us, uint32_t run_us, uint32_t skipped);
bool ap_rt_take(uint8_t loop, ap_rt_report *out);

/*
  sign of life of the main loop for a watchdog program
 */
#define AP_BEAT_LEN 64

typedef struct { uint64_t words[8]; } ap_beat;

bool ap_beat_init(ap_beat *beat);
// true when the main loop was in time: write out to the file
bool ap_beat_tick(ap_beat *beat, uint64_t now_us, uint64_t now_ns, uint32_t pid, bool armed, uint8_t (*out)[AP_BEAT_LEN]);

// check it one time at the start. false: this header and the library are from different versions
bool ap_rust_abi_check(uint32_t link, uint32_t runner, uint32_t motors, uint32_t beat, uint32_t data, uint32_t status, uint32_t report);
static inline bool ap_rust_abi_ok(void)
{
    return vesc_abi_ok() &&
        ap_rust_abi_check(sizeof(ap_link), sizeof(ap_link_runner), sizeof(ap_motors), sizeof(ap_beat),
                          sizeof(ap_link_data), sizeof(ap_link_status), sizeof(ap_rt_report));
}

#ifdef __cplusplus
}
#endif
