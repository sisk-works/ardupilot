/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  VESC motor controllers and battery packs on a CAN bus
 */
#pragma once

#include "AP_VESCCAN_config.h"

#if AP_VESCCAN_ENABLED

#include <AP_CANManager/AP_CANSensor.h>
#include <AP_ESC_Telem/AP_ESC_Telem_Backend.h>
#include <AP_HAL_Linux/rust/ap-linux-rust/ap_linux_rust.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <atomic>

class AP_VESCCAN;

class AP_VESCCAN_Driver : public CANSensor
#if HAL_WITH_ESC_TELEM
    , public AP_ESC_Telem_Backend
#endif
{
public:
    AP_VESCCAN_Driver(const AP_VESCCAN &front);

    CLASS_NO_COPY(AP_VESCCAN_Driver);

    // start the thread that sends
    bool start();

    // called by the main loop. One throttle from -1 to 1 for each motor
    void set_throttle(const float *values, uint8_t count, bool armed);

    bool motor(uint8_t id, vesc_motor &m);
    bool pack(uint8_t id, vesc_pack &p);
    bool total(vesc_total &t);

    // false when the pack must stay on the bus
    bool release_pack(uint8_t id);
    bool release_active();

    enum ap_motors_who sender() const { return ap_motors_who(_sender.load()); }

private:
    void handle_frame(AP_HAL::CANFrame &frame) override;
    void loop();
    void send_motors(uint64_t now_us);
    void poll_release();
    bool send(const vesc_frame &frame);
#if HAL_WITH_ESC_TELEM
    void update_telemetry(uint8_t n, uint8_t command);
#endif

    const AP_VESCCAN &_front;
    ap_motors _motors;
    std::atomic<uint8_t> _sender;
    uint16_t _heard;                // motors that sent a status frame

    HAL_Semaphore _sem;             // for the values below
    vesc_bus _bus;
    uint8_t _release_id;
    uint8_t _release_step;
};

class AP_VESCCAN {
public:
    AP_VESCCAN();

    CLASS_NO_COPY(AP_VESCCAN);

    static AP_VESCCAN *get_singleton() { return _singleton; }

    static const struct AP_Param::GroupInfo var_info[];

    void init();

    // called from SRV_Channels when there are new outputs
    void update();

    bool pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const;

    // motors, n is from 0. The number of the motors does not change after init()
    uint8_t num_motors() const { return _num_motors; }
    uint8_t motor_id(uint8_t n) const { return _first_id + n; }
    uint8_t motor_channel(uint8_t n) const { return _channel[n]; }
    uint8_t pole_pairs() const { return MAX(_poles.get() / 2, 1); }
    uint16_t rate_hz() const { return constrain_int16(_rate_hz, 50, 400); }
    bool is_current_mode() const;
    uint8_t command_mode() const { return _mode; }
    float command_scale() const { return _scale; }

    // battery packs. id is the CAN ID
    bool pack(uint8_t id, vesc_pack &p) const { auto *d = _driver.load(); return d != nullptr && d->pack(id, p); }
    bool total(vesc_total &t) const { auto *d = _driver.load(); return d != nullptr && d->total(t); }

    // switch off a pack so that a person can remove it
    bool release_pack(uint8_t id);

private:
    static AP_VESCCAN *_singleton;

    enum class Option : uint8_t {
        RELEASE_WHEN_ARMED = 1U<<0,
    };

    float throttle(uint8_t channel) const;

    AP_Int32 _motor_mask;
    AP_Int16 _id;
    AP_Int8 _mode;
    AP_Float _scale;
    AP_Int16 _rate_hz;
    AP_Int8 _poles;
    AP_Int32 _reversible_mask;
    AP_Int8 _options;

    static const uint8_t MAX_MOTORS = 12;
    uint8_t _num_motors;
    uint8_t _first_id;
    uint8_t _channel[MAX_MOTORS];
    // the failsafe of the vehicle calls update() from the timer thread, so the
    // other variables are ready before this pointer
    std::atomic<AP_VESCCAN_Driver *> _driver;
};

namespace AP {
    AP_VESCCAN *vesccan();
};

#endif  // AP_VESCCAN_ENABLED
