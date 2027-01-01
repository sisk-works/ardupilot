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
#include <AP_Rust/vesc-core-c/ap_vesc.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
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

    // called by the main loop at 10Hz. Then take all events
    void tick(const ap_vesc_limits &limits);
    bool next_event(ap_vesc_event &event);
    enum ap_vesc_alarm take_alarm();

    bool motor(uint8_t n, ap_vesc_motor &m);
    bool pack(uint8_t slot, ap_vesc_pack &p);
    bool total(ap_vesc_total &t);
    bool may_arm(const ap_vesc_limits &limits, ap_vesc_check &check);
    bool supply(ap_vesc_supply &s);

    // id 0 is the pack with the lowest charge. Writes the ID of the pack
    enum ap_vesc_answer release_pack(uint8_t &id);
    void release_refused();

    enum ap_winch_answer winch_command(uint8_t action, float length, float rate);
    bool winch(ap_winch &w);

    enum ap_motors_who sender() const { return ap_motors_who(_sender.load()); }

private:
    void handle_frame(AP_HAL::CANFrame &frame) override;
    void loop();
    void send_motors();
    bool send(const ap_vesc_frame &frame);
#if HAL_WITH_ESC_TELEM
    void update_telemetry(uint8_t n, uint8_t command);
#endif

    const AP_VESCCAN &_front;
    ap_motors _motors;
    std::atomic<uint8_t> _sender;

    HAL_Semaphore _sem;             // for _vesc
    ap_vesc _vesc;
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
    // CAN ID of the winch, 0 = none
    uint8_t winch_id() const { return _winch_id; }
    uint8_t motor_channel(uint8_t n) const { return _channel[n]; }
    uint8_t pole_pairs() const { return MAX(_poles.get() / 2, 1); }
    uint16_t rate_hz() const { return constrain_int16(_rate_hz, 50, 400); }
    bool is_current_mode() const;
    uint8_t command_mode() const { return _mode; }
    float command_scale() const { return _scale; }

    // called by the main loop at 10Hz: messages, limits and the log
    void update_10Hz();

    // sum over the battery packs that carry the bus
    bool total(ap_vesc_total &t) const { auto *d = _driver.load(); return d != nullptr && d->total(t); }

    // state of the bus, and the motor that stopped. For the failsafes of an armed vehicle
    bool supply(ap_vesc_supply &s) const { auto *d = _driver.load(); return d != nullptr && d->supply(s); }

    // V, the bus from the battery monitor VESC_BUS_BATT. Negative without a value
    float bus_voltage() const;

    // battery slots: the next pack that comes gets the first free one. Give
    // the instance of the battery monitor, get the slot or NO_SLOT
    static const uint8_t NO_SLOT = 255;
    uint8_t add_slot(uint8_t instance);
    bool pack(uint8_t slot, ap_vesc_pack &p) const { auto *d = _driver.load(); return d != nullptr && d->pack(slot, p); }

    // reason for a failsafe of the vehicle, each one comes one time. For the
    // battery monitor that has the sum
    void set_have_total() { _have_total = true; }
    enum ap_vesc_alarm take_alarm() { auto *d = _driver.load(); return d != nullptr ? d->take_alarm() : AP_VESC_NO_ALARM; }

    // switch off a pack so that a person can remove it. target is 0 for the
    // pack with the lowest charge, the number of a battery (from 2), or the
    // CAN ID of a pack (from 100)
    bool release_pack(uint8_t target);
    // the same for a mission that needs the bay for a new pack. A refused release makes the pickup impossible
    bool release_for_pickup(uint8_t target);

    // param2 of MAV_CMD_USER_1, against a mistake
    static const uint16_t RELEASE_CODE = 0x52AD;
    // param1 and param2 are possible values for release_pack(). Gives the number of the wrong one, or 0
    static uint8_t check_release_params(float param1, float param2);

    // MAV_CMD_DO_WINCH, from a ground station or a mission. length in m and
    // rate in m/s are positive for more line
    bool winch_command(float action, float length, float rate);
    // the winch lets the line go. False when there is no winch, or when there is proof that nothing hangs on the line
    bool release_line();
    void send_winch_status(const class GCS_MAVLINK &link) const;

    // SMART_BATTERY_INFO with the ID and the serial number of the pack in the next slot
    void send_pack_info(const class GCS_MAVLINK &link, uint8_t &slot) const;

private:
    static AP_VESCCAN *_singleton;

    enum class Option : uint8_t {
        RELEASE_WHEN_ARMED = 1U<<0,
    };

    float throttle(uint8_t channel) const;
    ap_vesc_limits limits() const;
    bool on_ground() const;
    void show_supply(enum ap_vesc_supply_state state, float volts) const;
    void show_event(const ap_vesc_event &event) const;
    void show_winch(MAV_SEVERITY severity, const char *text) const;
    bool winch(ap_winch &w) const { auto *d = _driver.load(); return _winch_id != 0 && d != nullptr && d->winch(w); }
    void battery_name(uint8_t slot, char *buf, uint8_t len) const;
    static void cells_text(uint16_t value, char *buf, uint8_t len);
    void controller_name(uint8_t n, uint8_t id, char *buf, uint8_t len) const;
#if HAL_LOGGING_ENABLED
    void write_log();
#endif

    AP_Int32 _motor_mask;
    AP_Int16 _id;
    AP_Int8 _mode;
    AP_Float _scale;
    AP_Int16 _rate_hz;
    AP_Int8 _poles;
    AP_Int32 _reversible_mask;
    AP_Int8 _options;
    AP_Int8 _min_packs;
    AP_Float _low_power;
    AP_Float _full_power;
    AP_Int8 _winch_can_id;
    AP_Float _winch_steps;
    AP_Float _winch_amps;
    AP_Float _winch_hold;
    AP_Float _winch_speed;
    AP_Float _winch_length;
    AP_Int8 _bus_battery;
    AP_Float _bus_min;

    bool _line_free;        // the clutch of the winch is open
    uint32_t _line_free_ms; // time of the command for it
    // the line is off the drum before this. Then the servo needs no power against the spring of the clutch
    static const uint16_t CLUTCH_OPEN_MS = 20000;
    void move_clutch() const;

    static const uint8_t MAX_MOTORS = 12;
    uint8_t _num_motors;
    uint8_t _first_id;
    uint8_t _channel[MAX_MOTORS];
    uint8_t _winch_id;
    static const uint8_t MAX_SLOTS = 8;
    uint8_t _num_slots;
    uint32_t _pack_info_ms;
    uint8_t _slot_instance[MAX_SLOTS];  // battery monitor of each slot
    bool _have_total;
    // the failsafe of the vehicle calls update() from the timer thread, so the
    // other variables are ready before this pointer
    std::atomic<AP_VESCCAN_Driver *> _driver;
};

namespace AP {
    AP_VESCCAN *vesccan();
};

#endif  // AP_VESCCAN_ENABLED
