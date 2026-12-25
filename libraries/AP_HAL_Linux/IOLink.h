#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#if HAL_LINUX_IOLINK_ENABLED

#if !AP_LINUX_RUST_ENABLED
#error "the link to the IO processor needs the Rust code, see AP_LINUX_RUST in hwdef.dat"
#endif

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/SPIDevice.h>
#include <AP_Math/AP_Math.h>

#include <AP_Rust/ap-linux-rust/ap_linux_rust.h>
#include "Thread.h"

namespace Linux {

/*
  SPI link to an IO processor. It makes the servo pulses, reads the RC receiver
  and measures voltages. It can have an IMU and a barometer, and it can fly the
  aircraft when no frames come for 50ms.

  A thread exchanges one frame of 96 bytes with it each millisecond. All other
  threads read and write atomic values, so nobody waits for the link. The logic
  is in AP_Rust/flight-core.
 */
class IOLink {
public:
    CLASS_NO_COPY(IOLink);
    IOLink() {}

    static IOLink &get() { return singleton; }

    // start the thread. It is safe to call this more than one time
    void init();

    // stop the frames at once. The IO processor takes control when armed
    void stop();

    // false when there is no data of the last 50ms
    bool read(ap_link_data &data) const;
    ap_link_status status() const;

    // for ap_motors_sender()
    enum ap_motors_link motors_link() const;

    void set_servo(uint8_t channel, uint16_t us) { ap_link_set_servo(&link, channel, us); }
    void set_rate(uint8_t group, uint16_t hz) { ap_link_set_rate(&link, group, hz); }
    // off: the outputs are permitted
    void set_safety(bool off) { ap_link_set_safety(&link, off); }

    // values of the backup control, see AP_Rust/io-link/src/params.rs
    bool set_param(uint8_t index, float value) { return ap_link_param_set(&link, index, value); }
    void commit_params() { ap_link_param_commit(&link); }
    void set_attitude(const Quaternion &q);

    // flags that a vehicle can set: AP_LINK_BACKUP_PERMITTED,
    // AP_LINK_HEATER_ENABLE and AP_LINK_FLIGHT_TERMINATION
    void set_vehicle_flags(uint16_t flags) { vehicle_flags = flags; }

    // temperature of the IMU of the IO processor in degrees C, negative: the heater is off
    void set_heater_target(const int8_t *target) { heater_target_ptr = target; }
    int8_t heater_target() const { return heater_target_ptr == nullptr ? -1 : *heater_target_ptr; }

    // the link stops the frames when the main loop stops
    void main_loop_ran();

    /*
      a sensor on the IO processor. The link thread calls it for each frame
      that has new data. False when all places are used
     */
    FUNCTOR_TYPEDEF(FrameCb, void, const ap_link_data &);
    bool register_callback(FrameCb cb);

private:
    static IOLink singleton;

    void tick();
    void write_log(uint32_t now_ms);

    ap_link link;
    ap_link_runner runner;
    PeriodicThread thread{FUNCTOR_BIND_MEMBER(&IOLink::tick, void)};
    AP_HAL::SPIDevice *dev;
    bool started;
    std::atomic<bool> stopped;
    std::atomic<uint16_t> vehicle_flags;
    uint32_t last_log_ms;
    const int8_t *heater_target_ptr;

    FrameCb callbacks[2];
    std::atomic<uint8_t> num_callbacks;
};

}

#endif  // HAL_LINUX_IOLINK_ENABLED
