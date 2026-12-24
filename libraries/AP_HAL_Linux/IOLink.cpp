#include "IOLink.h"

#if HAL_LINUX_IOLINK_ENABLED

#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>

// higher than the threads of the sensors. It uses the CPU for some microseconds only
#ifndef HAL_LINUX_IOLINK_PRIORITY
#define HAL_LINUX_IOLINK_PRIORITY 16
#endif

#ifndef HAL_LINUX_IOLINK_RATE
#define HAL_LINUX_IOLINK_RATE 1000
#endif

// name of the device in hwdef.dat
#ifndef HAL_LINUX_IOLINK_SPI_NAME
#define HAL_LINUX_IOLINK_SPI_NAME "iolink"
#endif

extern const AP_HAL::HAL &hal;

using namespace Linux;

IOLink IOLink::singleton;

void IOLink::init()
{
    if (started) {
        return;
    }
    started = true;
    if (!ap_rust_abi_ok() || !ap_link_init(&link, &runner)) {
        AP_HAL::panic("ap_linux_rust.h does not belong to this library");
    }
    dev = hal.spi->get_device_ptr(HAL_LINUX_IOLINK_SPI_NAME);
    if (dev == nullptr) {
        AP_HAL::panic("no SPI device " HAL_LINUX_IOLINK_SPI_NAME);
    }
    dev->set_speed(AP_HAL::Device::SPEED_HIGH);

    thread.set_rate(HAL_LINUX_IOLINK_RATE);
    thread.set_stats_loop(AP_RT_LINK);
    thread.set_stack_size(256 * 1024);
    if (!thread.start("ap-iolink", SCHED_FIFO, HAL_LINUX_IOLINK_PRIORITY)) {
        AP_HAL::panic("no thread for the link to the IO processor");
    }
}

void IOLink::stop()
{
    stopped = true;
}

/*
  the thread does not take the semaphore of the bus: another thread could hold
  it for many transfers. The kernel keeps the transfers of the devices apart,
  and each device has its own chip select in the kernel.
 */
void IOLink::tick()
{
    if (stopped) {
        return;
    }
    uint8_t tx[AP_LINK_FRAME_LEN];
    uint8_t rx[AP_LINK_FRAME_LEN];
    if (!ap_link_prepare(&link, &runner, AP_HAL::micros64(), &tx) ||
        !dev->transfer_fullduplex(tx, rx, sizeof(tx))) {
        return;
    }
    const uint64_t now_us = AP_HAL::micros64();
    ap_link_data data;
    if (ap_link_accept(&link, &runner, now_us, &rx) && ap_link_read(&link, now_us, &data)) {
        const uint8_t n = num_callbacks;
        for (uint8_t i=0; i<n; i++) {
            callbacks[i](data);
        }
    }
}

bool IOLink::register_callback(FrameCb cb)
{
    // only the main thread registers callbacks
    const uint8_t n = num_callbacks;
    if (n >= ARRAY_SIZE(callbacks)) {
        return false;
    }
    callbacks[n] = cb;
    num_callbacks = n + 1;
    return true;
}

bool IOLink::read(ap_link_data &data) const
{
    return ap_link_read(&link, AP_HAL::micros64(), &data);
}

ap_link_status IOLink::status() const
{
    ap_link_status s {};
    ap_link_get_status(&link, AP_HAL::micros64(), &s);
    return s;
}

enum ap_motors_link IOLink::motors_link() const
{
    const ap_link_status s = status();
    if (!s.good) {
        return AP_MOTORS_LINK_LOST;
    }
    return s.backup_active ? AP_MOTORS_BACKUP_ACTIVE : AP_MOTORS_LINK_GOOD;
}

void IOLink::set_attitude(const Quaternion &q)
{
    ap_link_set_attitude(&link, q.q1, q.q2, q.q3, q.q4);
}

void IOLink::main_loop_ran()
{
    uint16_t flags = AP_LINK_OUTPUTS_ENABLED | vehicle_flags;
    if (hal.util->get_soft_armed()) {
        flags |= AP_LINK_ARMED;
    }
    ap_link_set_flags(&link, flags);
    ap_link_main_loop_ran(&link, AP_HAL::micros64());

    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - last_log_ms >= 200) {
        last_log_ms = now_ms;
        write_log(now_ms);
    }
}

void IOLink::write_log(uint32_t now_ms)
{
#if HAL_LOGGING_ENABLED
    const ap_link_status s = status();
    ap_link_data d {};
    read(d);
// @LoggerMessage: IOL
// @Description: Link to the IO processor of a Linux board
// @Field: TimeUS: Time since system startup
// @Field: Good: 1 when a good frame came in the last 50ms
// @Field: Heard: 1 when the IO processor receives our frames
// @Field: Bkup: 1 when the backup control flies the aircraft
// @Field: Sync: State of the parameters of the backup control: 0 none, 1 being written, 2 correct, 3 a value was refused, 4 wrong version
// @Field: Tx: Number of frames that we sent
// @Field: Rx: Number of good frames that we received
// @Field: Rep: Number of frames that we received two times
// @Field: CRC: Number of frames with a bad checksum
// @Field: NoF: Number of transfers without an answer
// @Field: Sil: Number of frames that we did not send because the main loop stopped
// @Field: Flags: Flags from the IO processor
    AP::logger().WriteStreaming("IOL", "TimeUS,Good,Heard,Bkup,Sync,Tx,Rx,Rep,CRC,NoF,Sil,Flags", "QBBBBIIIIIIH",
                                AP_HAL::micros64(), uint8_t(s.good), uint8_t(s.heard), uint8_t(s.backup_active),
                                s.sync_state, s.sent, s.good_frames, s.repeated, s.crc_errors, s.no_frame, s.silent,
                                d.flags);
#endif
}

#endif  // HAL_LINUX_IOLINK_ENABLED
