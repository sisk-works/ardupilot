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

#include "AP_VESCCAN.h"

#if AP_VESCCAN_ENABLED

#include <AP_AHRS/AP_AHRS.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>
#if CONFIG_HAL_BOARD == HAL_BOARD_LINUX && HAL_LINUX_IOLINK_ENABLED
#include <AP_HAL_Linux/IOLink.h>
#endif

extern const AP_HAL::HAL &hal;

// status frames
#define VESC_STATUS 9
#define VESC_STATUS_4 16
#define VESC_STATUS_5 27

const AP_Param::GroupInfo AP_VESCCAN::var_info[] = {
    // @Param: BM
    // @DisplayName: VESC motor outputs
    // @Description: Servo outputs that are motors on the CAN bus. The first one has the CAN ID VESC_ID, the next one has the next ID. The scale of the throttle is from SERVOn_MIN to SERVOn_MAX
    // @Bitmask: 0:Servo 1,1:Servo 2,2:Servo 3,3:Servo 4,4:Servo 5,5:Servo 6,6:Servo 7,7:Servo 8,8:Servo 9,9:Servo 10,10:Servo 11,11:Servo 12,12:Servo 13,13:Servo 14,14:Servo 15,15:Servo 16
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("BM", 1, AP_VESCCAN, _motor_mask, 0),

    // @Param: ID
    // @DisplayName: VESC CAN ID of the first motor
    // @Description: CAN ID of the motor controller of the first motor. All motors must have an ID below 100: the IDs from 100 are for battery packs
    // @Range: 0 99
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("ID", 2, AP_VESCCAN, _id, 1),

    // @Param: MODE
    // @DisplayName: VESC command
    // @Description: Command for the throttle. A controller in speed mode needs a tuned speed controller
    // @Values: 0:Duty cycle,1:Motor current,3:Electrical RPM,10:Part of the maximum motor current
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("MODE", 3, AP_VESCCAN, _mode, 0),

    // @Param: SCALE
    // @DisplayName: VESC command at full throttle
    // @Description: Motor current in A, or electrical RPM, at full throttle. The other modes do not use it
    // @Range: 0 200000
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SCALE", 4, AP_VESCCAN, _scale, 0),

    // @Param: RATE
    // @DisplayName: VESC command rate
    // @Description: Rate of the commands. Four motors at 400Hz use half of a bus with 500 kbit/s
    // @Units: Hz
    // @Range: 50 400
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("RATE", 5, AP_VESCCAN, _rate_hz, 100),

    // @Param: POLES
    // @DisplayName: VESC motor poles
    // @Description: Number of magnet poles of a motor, for the speed in the telemetry
    // @Range: 2 120
    // @User: Standard
    AP_GROUPINFO("POLES", 6, AP_VESCCAN, _poles, 14),

    // @Param: RV
    // @DisplayName: VESC reversible outputs
    // @Description: Motors that can turn in both directions. The motor stops at SERVOn_TRIM
    // @Bitmask: 0:Servo 1,1:Servo 2,2:Servo 3,3:Servo 4,4:Servo 5,5:Servo 6,6:Servo 7,7:Servo 8,8:Servo 9,9:Servo 10,10:Servo 11,11:Servo 12,12:Servo 13,13:Servo 14,14:Servo 15,15:Servo 16
    // @User: Advanced
    AP_GROUPINFO("RV", 7, AP_VESCCAN, _reversible_mask, 0),

    // @Param: OPTIONS
    // @DisplayName: VESC options
    // @Description: Options of the VESC driver
    // @Bitmask: 0:Permit the release of a battery pack when armed
    // @User: Advanced
    AP_GROUPINFO("OPTIONS", 8, AP_VESCCAN, _options, 0),

    // @Param: PACKS
    // @DisplayName: VESC battery packs for the takeoff
    // @Description: Number of battery packs that must carry the bus before arming. With 2 or more a pack can fail or go out in flight
    // @Range: 0 20
    // @User: Standard
    AP_GROUPINFO("PACKS", 9, AP_VESCCAN, _min_packs, 0),

    // @Param: PWR_LOW
    // @DisplayName: VESC low battery power
    // @Description: The battery packs report the current that they can give now. When all packs together can give less than this power for 3 seconds, the action of BATT_FS_LOW_ACT starts. It also stops arming. 0 switches this off
    // @Units: W
    // @Range: 0 50000
    // @User: Standard
    AP_GROUPINFO("PWR_LOW", 10, AP_VESCCAN, _low_power, 0),

    // @Param: WN_ID
    // @DisplayName: VESC CAN ID of the winch
    // @Description: CAN ID of the motor controller of the winch. It must not be an ID of a motor. 0 is no winch
    // @Range: 0 99
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("WN_ID", 11, AP_VESCCAN, _winch_can_id, 0),

    // @Param: WN_STEPS
    // @DisplayName: VESC winch steps for each metre
    // @Description: Steps of the tachometer in the motor controller for 1 m of line: 3 x motor poles x gear ratio / circumference of the reel. Negative when the line comes in with a positive motor speed
    // @User: Standard
    AP_GROUPINFO("WN_STEPS", 12, AP_VESCCAN, _winch_steps, 0),

    // @Param: WN_AMPS
    // @DisplayName: VESC winch current limit
    // @Description: Limit of the motor current when the winch moves. The pull must seat the load, and must be less than the slip of the clutch
    // @Units: A
    // @Range: 0 200
    // @User: Standard
    AP_GROUPINFO("WN_AMPS", 13, AP_VESCCAN, _winch_amps, 0),

    // @Param: WN_HOLD
    // @DisplayName: VESC winch hold current
    // @Description: Motor current that holds the line when the winch does not move. It must hold more than the slip of the clutch
    // @Units: A
    // @Range: 0 200
    // @User: Standard
    AP_GROUPINFO("WN_HOLD", 14, AP_VESCCAN, _winch_hold, 0),

    // @Param: WN_SPEED
    // @DisplayName: VESC winch speed
    // @Description: Largest speed of the line, and the speed of a command without a rate
    // @Units: m/s
    // @Range: 0.2 5
    // @User: Standard
    AP_GROUPINFO("WN_SPEED", 15, AP_VESCCAN, _winch_speed, 1),

    // @Param: WN_LENGTH
    // @DisplayName: VESC winch line length
    // @Description: The most line that the winch lets out
    // @Units: m
    // @Range: 0 100
    // @User: Standard
    AP_GROUPINFO("WN_LENGTH", 16, AP_VESCCAN, _winch_length, 0),

    // @Param: BUS_BATT
    // @DisplayName: VESC battery monitor of the bus voltage
    // @Description: Number of the battery monitor that measures the voltage of the bus without CAN, for example an analog one. When all packs and motor controllers are silent, this voltage says if the bus is dead or if the CAN cable is cut. 0 is none: then a silent bus is a dead bus
    // @Range: 0 9
    // @User: Standard
    AP_GROUPINFO("BUS_BATT", 17, AP_VESCCAN, _bus_battery, 0),

    // @Param: BUS_MIN
    // @DisplayName: VESC lowest bus voltage
    // @Description: The motors give no thrust from a bus with less than this voltage. It must be higher than the voltage of a motor that the air turns. 0 is none: then no voltage says that the bus has power
    // @Units: V
    // @Range: 0 100
    // @User: Standard
    AP_GROUPINFO("BUS_MIN", 18, AP_VESCCAN, _bus_min, 0),

    // @Param: PWR_FULL
    // @DisplayName: VESC power for full throttle
    // @Description: In flight a pack can be released only when the other packs report that they can give this power. The load at the time of the release can be much less than the load of the pickup. 0 compares only with the load at the time of the release
    // @Units: W
    // @Range: 0 50000
    // @User: Standard
    AP_GROUPINFO("PWR_FULL", 19, AP_VESCCAN, _full_power, 0),

    AP_GROUPEND
};

AP_VESCCAN::AP_VESCCAN()
{
    AP_Param::setup_object_defaults(this, var_info);
    _singleton = this;
}

void AP_VESCCAN::init()
{
    if (_driver != nullptr) {
        return;
    }
    bool found = false;
    for (uint8_t i=0; i<HAL_NUM_CAN_IFACES; i++) {
        found |= CANSensor::get_driver_type(i) == AP_CAN::Protocol::VESC;
    }
    if (!found) {
        return;
    }

    _first_id = constrain_int16(_id, 0, 99);
    const uint32_t mask = _motor_mask;
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS && _num_motors < MAX_MOTORS; i++) {
        if (mask & (1UL << i)) {
            _channel[_num_motors++] = i;
        }
    }
    // the winch is one more controller after the motors. A motor with its ID would move it
    const int16_t winch_id = _winch_can_id;
    if (winch_id > 0 && winch_id < 100 && _num_motors < MAX_MOTORS &&
        (winch_id < _first_id || winch_id >= _first_id + _num_motors)) {
        _winch_id = winch_id;
    }

    auto *driver = NEW_NOTHROW AP_VESCCAN_Driver(*this);
    if (driver == nullptr || !driver->start()) {
        AP_BoardConfig::allocation_error("VESC driver");
    }
    _driver = driver;
}

bool AP_VESCCAN::is_current_mode() const
{
    return _mode == AP_MOTORS_CURRENT || _mode == AP_MOTORS_CURRENT_REL;
}

/*
  the outputs have the stop of the motors, the limits and the slew rate
 */
float AP_VESCCAN::throttle(uint8_t channel) const
{
    const SRV_Channel *c = SRV_Channels::srv_channel(channel);
    if (c == nullptr || c->get_output_pwm() == 0) {
        return 0;
    }
    const float pwm = c->get_output_pwm();
    const float low = c->get_output_min();
    const float high = c->get_output_max();
    if (high <= low) {
        return 0;
    }
    if (uint32_t(_reversible_mask) & (1UL << channel)) {
        const float stop = c->get_trim();
        const float room = pwm > stop ? high - stop : stop - low;
        if (!is_positive(room)) {
            return 0;
        }
        const float value = constrain_float((pwm - stop) / room, -1, 1);
        return c->get_reversed() ? -value : value;
    }
    const float value = constrain_float((pwm - low) / (high - low), 0, 1);
    return c->get_reversed() ? 1 - value : value;
}

void AP_VESCCAN::update()
{
    auto *driver = _driver.load();
    if (driver == nullptr) {
        return;
    }
    float values[MAX_MOTORS];
    for (uint8_t i=0; i<_num_motors; i++) {
        values[i] = throttle(_channel[i]);
    }
    if (!hal.util->get_soft_armed() || AP_HAL::millis() - _line_free_ms > CLUTCH_OPEN_MS) {
        _line_free = false;
    }
    if (_winch_id != 0) {
        move_clutch();
    }
    const bool armed = hal.util->get_soft_armed() &&
                       hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED;
    driver->set_throttle(values, _num_motors, armed);
}

float AP_VESCCAN::bus_voltage() const
{
#if AP_BATTERY_ENABLED
    const int8_t instance = _bus_battery - 1;
    const auto &battery = AP::battery();
    if (instance >= 0 && battery.healthy(instance)) {
        const auto type = battery.configured_type(instance);
        // the packs are not a second source
        if (type != AP_BattMonitor::Type::VESC && type != AP_BattMonitor::Type::VESC_PACK) {
            return MAX(battery.voltage(instance), 0);
        }
    }
#endif
    return -1;
}

/*
  a value that is missing is no proof. When the autopilot started again in
  the air, a pack can hang on the line of the winch
 */
bool AP_VESCCAN::on_ground() const
{
#if AP_GPS_ENABLED
    float airspeed;
    return !hal.util->was_watchdog_reset() &&
           AP::gps().status() >= AP_GPS_FixType::FIX_3D && AP::gps().ground_speed() < 3 &&
           AP::ahrs().airspeed_EAS(airspeed) && airspeed < 8;
#else
    return false;
#endif
}

ap_vesc_limits AP_VESCCAN::limits() const
{
    ap_vesc_limits l {};
    l.v_bus = bus_voltage();
    l.v_min = MAX(_bus_min.get(), 0);
    l.measured = _bus_battery > 0;
    l.power = MAX(_low_power.get(), 0);
    l.full = MAX(_full_power.get(), 0);
    l.packs = constrain_int16(_min_packs, 0, 20);
    l.slots = _num_slots;
    l.armed = hal.util->get_soft_armed();
    l.ground = _winch_id != 0 && on_ground();
    l.winch.id = _winch_id;
    l.winch.steps = _winch_steps;
    l.winch.amps = _winch_amps;
    l.winch.hold = _winch_hold;
    l.winch.speed = _winch_speed;
    l.winch.length = _winch_length;
    return l;
}

bool AP_VESCCAN::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    auto *driver = _driver.load();
    if (driver == nullptr) {
        if (_motor_mask != 0 || _min_packs > 0 || _winch_can_id != 0) {
            hal.util->snprintf(failure_msg, failure_msg_len, "VESC: no CAN port has the protocol");
            return false;
        }
        return true;
    }
    if (_num_motors > 0) {
        if ((_mode == AP_MOTORS_CURRENT || _mode == AP_MOTORS_ERPM) && !is_positive(_scale)) {
            hal.util->snprintf(failure_msg, failure_msg_len, "VESC: set VESC_SCALE");
            return false;
        }
        if (driver->sender() == AP_MOTORS_WAIT) {
            hal.util->snprintf(failure_msg, failure_msg_len, "VESC: another node commands the motors");
            return false;
        }
    }
    if (_bus_battery > 0 && !is_positive(_bus_min)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: set VESC_BUS_MIN");
        return false;
    }
    if (_winch_can_id != _winch_id) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Winch: bad VESC_WN_ID");
        return false;
    }
    if (_winch_id != 0 && (is_zero(_winch_steps) || !is_positive(_winch_amps) || !is_positive(_winch_hold) ||
                           !is_positive(_winch_speed) || !is_positive(_winch_length))) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Winch: set VESC_WN_*");
        return false;
    }
    const ap_vesc_limits l = limits();
    if ((l.packs > 0 || is_positive(l.power)) && !_have_total) {
        // nobody starts a failsafe when a pack is lost
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: no battery monitor has type 33");
        return false;
    }
    ap_vesc_check c {};
    if (driver->may_arm(l, c)) {
        return true;
    }
    switch (ap_vesc_refusal(c.refusal)) {
    case AP_VESC_RELEASE_ACTIVE:
        hal.util->snprintf(failure_msg, failure_msg_len, "Pack %u: release is not complete", unsigned(c.id));
        break;
    case AP_VESC_REFUSE_MOTOR_SILENT: {
        char name[32];
        controller_name(c.n, c.id, name, sizeof(name));
        hal.util->snprintf(failure_msg, failure_msg_len, "%s is silent", name);
        break;
    }
    case AP_VESC_REFUSE_MOTOR_FAULT: {
        char name[32];
        controller_name(c.n, c.id, name, sizeof(name));
        hal.util->snprintf(failure_msg, failure_msg_len, "%s has fault %u", name, unsigned(c.value));
        break;
    }
    case AP_VESC_REFUSE_WINCH_SILENT:
        hal.util->snprintf(failure_msg, failure_msg_len, "Winch: no status 1 or 5 (ID %u)", unsigned(c.id));
        break;
    case AP_VESC_REFUSE_PACK_FAULT:
        hal.util->snprintf(failure_msg, failure_msg_len, "Pack %u: has a fault", unsigned(c.id));
        break;
    case AP_VESC_REFUSE_PACK_WARM: {
        char cells[24];
        cells_text(c.value, cells, sizeof(cells));
        hal.util->snprintf(failure_msg, failure_msg_len, "Pack %u: not ready, %s", unsigned(c.id), cells);
        break;
    }
    case AP_VESC_REFUSE_FEW_PACKS:
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: %u of %u packs carry the bus", unsigned(c.n), unsigned(c.value));
        break;
    case AP_VESC_REFUSE_LOW_POWER:
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: packs can only give %u W", unsigned(c.value));
        break;
    case AP_VESC_REFUSE_NO_VOLTAGE:
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: packs send no voltage");
        break;
    case AP_VESC_REFUSE_BUS_VOLTAGE:
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: battery %d has %.1f V, not the bus", int(_bus_battery), c.value * 0.1);
        break;
    case AP_VESC_MAY_ARM:
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: driver error");
        break;
    }
    return false;
}

uint8_t AP_VESCCAN::add_slot(uint8_t instance)
{
    if (_num_slots >= MAX_SLOTS) {
        return NO_SLOT;
    }
    _slot_instance[_num_slots] = instance;
    return _num_slots++;
}

void AP_VESCCAN::update_10Hz()
{
    auto *driver = _driver.load();
    if (driver == nullptr) {
        return;
    }
    driver->tick(limits());
    ap_vesc_event event;
    // the list in the driver has 16 events
    for (uint8_t i=0; i<16 && driver->next_event(event); i++) {
        show_event(event);
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (_num_slots > 0 && now_ms - _pack_info_ms >= 2000) {
        _pack_info_ms = now_ms;
        gcs().send_message(MSG_SMART_BATTERY_INFO);
    }
#if HAL_LOGGING_ENABLED
    write_log();
#endif
}

void AP_VESCCAN::battery_name(uint8_t slot, char *buf, uint8_t len) const
{
    if (slot < _num_slots) {
        hal.util->snprintf(buf, len, "is battery %u", unsigned(_slot_instance[slot] + 1));
    } else {
        hal.util->snprintf(buf, len, _num_slots > 0 ? "found, no free battery slot" : "found");
    }
}

// the warmest cell in 0.1 C, 0 = not known
void AP_VESCCAN::cells_text(uint16_t value, char *buf, uint8_t len)
{
    if (value == 0) {
        hal.util->snprintf(buf, len, "board hot or no data");
    } else {
        hal.util->snprintf(buf, len, "cells have %.1f C", value * 0.1);
    }
}

void AP_VESCCAN::controller_name(uint8_t n, uint8_t id, char *buf, uint8_t len) const
{
    if (n >= _num_motors) {
        hal.util->snprintf(buf, len, "Winch: VESC (ID %u)", unsigned(id));
    } else {
        hal.util->snprintf(buf, len, "VESC: motor %u (ID %u)", unsigned(n + 1), unsigned(id));
    }
}

void AP_VESCCAN::show_winch(MAV_SEVERITY severity, const char *text) const
{
    ap_winch w {};
    IGNORE_RETURN(winch(w));
    GCS_SEND_TEXT(severity, "Winch: %s, %.1f m out", text, double(w.length));
}

/*
  each text says what the motors do now
 */
void AP_VESCCAN::show_supply(enum ap_vesc_supply_state state, float volts) const
{
    char text[12] = "power";
    if (is_positive(volts)) {
        hal.util->snprintf(text, sizeof(text), "%.1f V", double(volts));
    }
    switch (state) {
    case AP_VESC_SUPPLY_NONE:
        break;
    case AP_VESC_SUPPLY_GOOD:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Packs carry the bus again");
        break;
    case AP_VESC_SUPPLY_PACKS_SILENT:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Packs silent, bus has %s: motors work", text);
        break;
    case AP_VESC_SUPPLY_CUT:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "CAN cut, bus has %s: motors obey the PWM", text);
        break;
    case AP_VESC_SUPPLY_DEAD:
        GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "No pack carries the bus: no thrust");
        break;
    case AP_VESC_SUPPLY_BLIND:
        GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "No pack carries the bus, voltage not known");
        break;
    }
}

void AP_VESCCAN::show_event(const ap_vesc_event &e) const
{
    const unsigned id = e.id;
    char name[32];
    controller_name(e.n, e.id, name, sizeof(name));
    char cells[24];
    cells_text(e.value, cells, sizeof(cells));
    switch (ap_vesc_what(e.what)) {
    case AP_VESC_NOTHING:
        break;
    case AP_VESC_PACK_FOUND:
        battery_name(e.n, name, sizeof(name));
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Pack %u: %s", id, name);
        break;
    case AP_VESC_PACK_OFF:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Pack %u: off the bus", id);
        break;
    case AP_VESC_PACK_GONE:
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Pack %u: gone", id);
        break;
    case AP_VESC_PACK_LOST:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Pack %u: lost", id);
        break;
    case AP_VESC_PACK_FAULT_FOUND:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Pack %u: fault", id);
        break;
    case AP_VESC_RELEASED:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Pack %u: released, remove it", id);
        break;
    case AP_VESC_RELEASE_FAILED:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, e.n != 0 ? "Pack %u: still in its bay, try %u comes" : "Pack %u: release failed", id, unsigned(e.n));
        break;
    case AP_VESC_LOW_POWER:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Packs can only give %u W", unsigned(e.value));
        break;
    case AP_VESC_SUPPLY:
        show_supply(ap_vesc_supply_state(e.n), e.value * 0.1);
        break;
    case AP_VESC_MOTOR_FOUND:
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s found", name);
        break;
    case AP_VESC_MOTOR_SILENT:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "%s is silent", name);
        break;
    case AP_VESC_MOTOR_FAULT:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "%s fault %u", name, unsigned(e.value));
        break;
    case AP_VESC_MOTOR_FAULT_GONE:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s fault %u is gone", name, unsigned(e.value));
        break;
    case AP_VESC_WINCH_THERE:
        show_winch(MAV_SEVERITY_INFO, "holds");
        break;
    case AP_VESC_WINCH_STALLED:
        show_winch(MAV_SEVERITY_WARNING, "stalled");
        break;
    case AP_VESC_WINCH_FULL:
        show_winch(MAV_SEVERITY_NOTICE, "hook is in");
        break;
    case AP_VESC_WINCH_PACK:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Winch: pack %u is in the bay", id);
        break;
    case AP_VESC_WINCH_STOPPED:
        show_winch(MAV_SEVERITY_CRITICAL, "no signal, stopped");
        break;
    case AP_VESC_MOTOR_STOPPED:
        GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "%s stopped%s", name, e.value != 0 ? ", no power" : "");
        break;
    case AP_VESC_MOTOR_PWM:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "%s works with the PWM", name);
        break;
    case AP_VESC_NO_PICKUP:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "No free bay: no line out, no pickup");
        break;
    case AP_VESC_WINCH_OUT:
        show_winch(MAV_SEVERITY_INFO, "bay is free, line out");
        break;
    case AP_VESC_PWM_ONLY:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Motors silent on CAN: they obey the PWM");
        break;
    case AP_VESC_PACK_WARM:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pack %u: warm, %s, fly shorter", id, cells);
        break;
    case AP_VESC_PACK_HOT:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pack %u: hot, %s", id, cells);
        break;
    case AP_VESC_ALL_HOT:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "All packs hot, %s: %s", cells, e.n != 0 ? "pickup goes on" : "land");
        break;
    }
}

#if HAL_LOGGING_ENABLED
/*
  which pack is in which battery. The values of the battery are in BAT
 */
void AP_VESCCAN::write_log()
{
    ap_winch w;
    if (winch(w)) {
        // @LoggerMessage: VWIN
        // @Description: Winch on the VESC bus
        // @Field: TimeUS: Time since system startup
        // @Field: St: state: 0 off, 1 holds, 2 line out, 3 line in, 4 free
        // @Field: Ok: 1 when the status frames come
        // @Field: Len: line that is out
        // @Field: Want: length at the end of the movement
        // @Field: Spd: speed of the line, positive is out
        // @Field: Im: motor current
        // @Field: Ib: current from the bus
        // @Field: Tm: temperature of the motor
        AP::logger().WriteStreaming("VWIN", "TimeUS,St,Ok,Len,Want,Spd,Im,Ib,Tm", "s--mmnAAO", "F--000000", "QBBffffff",
                                    AP_HAL::micros64(),
                                    w.state,
                                    uint8_t(w.healthy),
                                    double(w.length),
                                    double(w.target),
                                    double(w.speed),
                                    double(w.current),
                                    double(w.current_in),
                                    double(w.temp_motor));
    }
    for (uint8_t i=0; i<_num_slots; i++) {
        ap_vesc_pack p;
        if (!pack(i, p)) {
            continue;
        }
        // @LoggerMessage: VPCK
        // @Description: Battery pack on the VESC bus
        // @Field: TimeUS: Time since system startup
        // @Field: Inst: battery instance number, as in BAT
        // @Field: ID: CAN ID of the pack
        // @Field: Ser: low 24 bits of the serial number
        // @Field: St: state: 0 sleep, 1 check, 2 precharge, 3 match, 4 carries the bus, 5 leaves, 6 released, 7 fault
        // @Field: Lost: 1 when the pack went off the bus without a word
        // @Field: Vbus: voltage of the bus at the pack
        // @Field: Ibus: current into the bus
        // @Field: Imax: largest current that the pack can give now
        // @Field: Heat: 0 ready for a takeoff, 1 not ready, 2 heat reduces the power. 1 and 2 also without cell data
        AP::logger().WriteStreaming("VPCK", "TimeUS,Inst,ID,Ser,St,Lost,Vbus,Ibus,Imax,Heat", "s#----vAA-", "F-----000-", "QBBIBBfffB",
                                    AP_HAL::micros64(),
                                    _slot_instance[i],
                                    p.id,
                                    p.serial,
                                    p.state,
                                    uint8_t(p.lost),
                                    double(p.v_bus),
                                    double(p.i_bus),
                                    double(p.i_max),
                                    uint8_t(p.hot ? 2 : p.ready ? 0 : 1));
    }
}
#endif  // HAL_LOGGING_ENABLED

uint8_t AP_VESCCAN::check_release_params(float param1, float param2)
{
    // not a number is also wrong
    if (!(param1 >= 0 && param1 <= 119)) {
        return 1;
    }
    return is_equal(param2, float(RELEASE_CODE)) ? 0 : 2;
}

bool AP_VESCCAN::release_pack(uint8_t target)
{
    auto *driver = _driver.load();
    if (driver == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Release refused: no VESC bus");
        return false;
    }
    if (hal.util->get_soft_armed() && (_options & uint8_t(Option::RELEASE_WHEN_ARMED)) == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Release refused: armed, see VESC_OPTIONS");
        return false;
    }
    uint8_t id = target;
    if (target > 0 && target < 100) {
        // the number of a battery
        id = 0;
        for (uint8_t i=0; i<_num_slots; i++) {
            ap_vesc_pack p;
            if (_slot_instance[i] + 1 == target && pack(i, p)) {
                id = p.id;
            }
        }
        if (id == 0) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Release refused: no pack is battery %u", unsigned(target));
            return false;
        }
    }
    const char *reason = nullptr;
    switch (driver->release_pack(id)) {
    case AP_VESC_RELEASE_STARTED:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Pack %u: release started", unsigned(id));
        return true;
    case AP_VESC_RELEASE_UNKNOWN:
        reason = "not found";
        break;
    case AP_VESC_RELEASE_LAST_PACK:
        reason = "no other pack";
        break;
    case AP_VESC_RELEASE_TOO_WEAK:
        reason = "others too weak";
        break;
    case AP_VESC_RELEASE_BUSY:
        reason = "other release active";
        break;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pack %u: release refused, %s", unsigned(id), reason);
    return false;
}

bool AP_VESCCAN::release_for_pickup(uint8_t target)
{
    if (release_pack(target)) {
        return true;
    }
    auto *driver = _driver.load();
    if (driver != nullptr) {
        driver->release_refused();
    }
    return false;
}

bool AP_VESCCAN::winch_command(float action, float length, float rate)
{
    auto *driver = _driver.load();
    if (driver == nullptr || _winch_id == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Winch refused: no winch");
        return false;
    }
    const uint8_t number = isfinite(action) && action >= 0 && action <= 254 ? uint8_t(action) : 255;
    if (number != WINCH_RELAXED && number != WINCH_HOLD &&
        hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Winch refused: safety switch");
        return false;
    }
    if (number == WINCH_ABANDON_LINE) {
        // the servo works also when the controller of the winch is silent
        _line_free = true;
        _line_free_ms = AP_HAL::millis();
        move_clutch();
    }
    const char *reason = nullptr;
    switch (driver->winch_command(number, length, rate)) {
    case AP_WINCH_STARTED: {
        _line_free = number == WINCH_ABANDON_LINE;
        ap_winch w {};
        IGNORE_RETURN(winch(w));
        const char *text[] { "relaxed", "holds", "line out", "line in", "line is free" };
        show_winch(MAV_SEVERITY_INFO, text[MIN(w.state, 4)]);
        return true;
    }
    case AP_WINCH_WAITS:
        _line_free = false;
        show_winch(MAV_SEVERITY_INFO, "waits for a free bay");
        return true;
    case AP_WINCH_NO_BAY:
        reason = "pack still in its bay";
        break;
    case AP_WINCH_NONE:
        reason = "no winch";
        break;
    case AP_WINCH_NOT_SET:
        reason = "set VESC_WN_*";
        break;
    case AP_WINCH_SILENT:
        reason = "silent";
        break;
    case AP_WINCH_WRONG:
        reason = "wrong command";
        break;
    case AP_WINCH_TOO_LONG:
        reason = "more than VESC_WN_LENGTH";
        break;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Winch refused: %s", reason);
    return false;
}

// the servo that opens the clutch between the drum and the motor of the winch
void AP_VESCCAN::move_clutch() const
{
    SRV_Channels::set_output_limit(SRV_Channel::k_winch_clutch, _line_free ? SRV_Channel::Limit::MAX : SRV_Channel::Limit::MIN);
}

bool AP_VESCCAN::release_line()
{
    if (_winch_id == 0) {
        return false;
    }
    // the length is no proof: line that slips through the clutch is not in it. A silent winch proves nothing
    ap_winch w;
    if (winch(w) && w.healthy && w.empty) {
        return false;
    }
    return winch_command(WINCH_ABANDON_LINE, 0, 0) || SRV_Channels::function_assigned(SRV_Channel::k_winch_clutch);
}

void AP_VESCCAN::send_winch_status(const GCS_MAVLINK &link) const
{
    ap_winch w;
    if (!winch(w)) {
        return;
    }
    uint32_t flags = 0;
    if (w.healthy) {
        flags |= MAV_WINCH_STATUS_HEALTHY;
    }
    if (w.full) {
        flags |= MAV_WINCH_STATUS_FULLY_RETRACTED;
    }
    if (w.state == AP_WINCH_OUT || w.state == AP_WINCH_IN) {
        flags |= MAV_WINCH_STATUS_MOVING;
    }
    mavlink_msg_winch_status_send(link.get_chan(),
                                  AP_HAL::micros64(),
                                  w.length,
                                  w.speed,
                                  NaNf,             // tension
                                  w.v_in,
                                  w.current_in,
                                  w.temp_motor,
                                  flags);
}

void AP_VESCCAN::send_pack_info(const GCS_MAVLINK &link, uint8_t &slot) const
{
    if (_num_slots == 0) {
        return;
    }
    slot = (slot + 1) % _num_slots;
    char serial[MAVLINK_MSG_SMART_BATTERY_INFO_FIELD_SERIAL_NUMBER_LEN] {};
    char name[MAVLINK_MSG_SMART_BATTERY_INFO_FIELD_DEVICE_NAME_LEN] {};
    const char date[MAVLINK_MSG_SMART_BATTERY_INFO_FIELD_MANUFACTURE_DATE_LEN] {};
    ap_vesc_pack p;
    const bool here = pack(slot, p);
    if (here) {
        hal.util->snprintf(serial, sizeof(serial), "%u", unsigned(p.serial));
        hal.util->snprintf(name, sizeof(name), "Pack %u", unsigned(p.id));
    }
    mavlink_msg_smart_battery_info_send(link.get_chan(),
                                        _slot_instance[slot],
                                        here ? MAV_BATTERY_FUNCTION_ALL : MAV_BATTERY_FUNCTION_UNKNOWN,
                                        MAV_BATTERY_TYPE_UNKNOWN,
                                        -1,             // capacity
                                        -1,
                                        UINT16_MAX,     // cycles
                                        serial,
                                        name,
                                        0,              // weight
                                        UINT16_MAX,     // limits of the cell voltage
                                        UINT16_MAX,
                                        UINT16_MAX,
                                        0,
                                        here ? p.cells : 0,
                                        0,              // limits of the current
                                        0,
                                        date);
}

AP_VESCCAN_Driver::AP_VESCCAN_Driver(const AP_VESCCAN &front) :
    CANSensor("vesc-rx"),
    _front(front)
{
}

bool AP_VESCCAN_Driver::start()
{
    uint8_t ids[16];
    const uint8_t count = MIN(_front.num_motors(), ARRAY_SIZE(ids));
    for (uint8_t i=0; i<count; i++) {
        ids[i] = _front.motor_id(i);
    }
    uint8_t nodes = count;
    if (_front.winch_id() != 0 && nodes < ARRAY_SIZE(ids)) {
        ids[nodes++] = _front.winch_id();
    }
    if (!ap_vesc_abi_ok() || !ap_vesc_init(&_vesc, ids, nodes) || !ap_motors_init(&_motors)) {
        return false;
    }
    ap_motors_configure(&_motors, _front.command_mode(), _front.command_scale(), ids, count);

    register_driver(AP_CAN::Protocol::VESC);
    return hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_VESCCAN_Driver::loop, void), "vesc-tx", 2048,
                                        AP_HAL::Scheduler::PRIORITY_CAN, 0);
}

void AP_VESCCAN_Driver::set_throttle(const float *values, uint8_t count, bool armed)
{
    ap_motors_set(&_motors, values, count, armed, AP_HAL::millis());
}

/*
  send at fixed times. A late run does not move the next one
 */
void AP_VESCCAN_Driver::loop()
{
    while (!hal.scheduler->is_system_initialized()) {
        hal.scheduler->delay(10);
    }
    const uint32_t period_us = 1000000UL / _front.rate_hz();
    uint64_t next_us = AP_HAL::micros64();
    ap_vesc_frame frame {};
    bool have_frame = false;
    while (true) {
        next_us += period_us;
        const uint64_t now_us = AP_HAL::micros64();
        if (next_us > now_us) {
            hal.scheduler->delay_microseconds(next_us - now_us);
        } else {
            next_us = now_us;
        }
        send_motors();
        // release frames and questions. A full bus does not remove them
        if (!have_frame) {
            WITH_SEMAPHORE(_sem);
            have_frame = ap_vesc_next_frame(&_vesc, AP_HAL::millis(), &frame);
        }
        if (have_frame && send(frame)) {
            have_frame = false;
        }
    }
}

void AP_VESCCAN_Driver::send_motors()
{
#if CONFIG_HAL_BOARD == HAL_BOARD_LINUX && HAL_LINUX_IOLINK_ENABLED
    const enum ap_motors_link link = Linux::IOLink::get().motors_link();
#else
    const enum ap_motors_link link = AP_MOTORS_NO_IO_PROCESSOR;
#endif
    const uint32_t now_ms = AP_HAL::millis();
    _sender = ap_motors_sender(&_motors, link, now_ms);
    if (_sender != AP_MOTORS_WE_SEND) {
        return;
    }
    ap_vesc_frame frame;
    for (uint8_t i=0; ap_motors_frame(&_motors, i, now_ms, &frame); i++) {
        send(frame);
    }
}

bool AP_VESCCAN_Driver::send(const ap_vesc_frame &frame)
{
    AP_HAL::CANFrame out(frame.eid | AP_HAL::CANFrame::FlagEFF, frame.data, frame.len);
    // an old command is dangerous, so it does not wait for the bus
    return write_frame(out, 0, 1000000UL / _front.rate_hz());
}

void AP_VESCCAN_Driver::handle_frame(AP_HAL::CANFrame &frame)
{
    if (!frame.isExtended() || frame.isErrorFrame() || frame.isRemoteTransmissionRequest()) {
        return;
    }
    const uint32_t eid = frame.id & AP_HAL::CANFrame::MaskExtID;
    const uint32_t now_ms = AP_HAL::millis();
    ap_motors_on_frame(&_motors, eid, now_ms);
    {
        WITH_SEMAPHORE(_sem);
        if (!ap_vesc_receive(&_vesc, eid, frame.data, frame.dlc, now_ms)) {
            return;
        }
        if ((eid >> 8) == VESC_STATUS) {
            ap_vesc_watch_stop(&_vesc, &_motors, eid & 0xFF, now_ms);
        }
    }
#if HAL_WITH_ESC_TELEM
    for (uint8_t i=0; i<_front.num_motors(); i++) {
        if (_front.motor_id(i) == (eid & 0xFF)) {
            update_telemetry(i, (eid >> 8) & 0xFF);
        }
    }
#endif
}

#if HAL_WITH_ESC_TELEM
void AP_VESCCAN_Driver::update_telemetry(uint8_t n, uint8_t command)
{
    ap_vesc_motor m;
    if (!motor(n, m)) {
        return;
    }
    const uint8_t channel = _front.motor_channel(n);
    TelemetryData t {};
    switch (command) {
    case VESC_STATUS:
        update_rpm(channel, float(m.erpm) / _front.pole_pairs());
        break;
    case VESC_STATUS_4: {
        t.temperature_cdeg = m.temp_fet * 100;
        t.motor_temp_cdeg = m.temp_motor * 100;
        t.current = m.current_in;
        uint16_t types = TelemetryType::TEMPERATURE | TelemetryType::MOTOR_TEMPERATURE | TelemetryType::CURRENT;
#if AP_EXTENDED_ESC_TELEM_ENABLED
        t.flags = m.fault;
        types |= TelemetryType::FLAGS;
#endif
        update_telem_data(channel, t, types);
        break;
    }
    case VESC_STATUS_5:
        t.voltage = m.v_in;
        update_telem_data(channel, t, TelemetryType::VOLTAGE);
        break;
    }
}
#endif  // HAL_WITH_ESC_TELEM

void AP_VESCCAN_Driver::tick(const ap_vesc_limits &limits)
{
    WITH_SEMAPHORE(_sem);
    ap_vesc_tick(&_vesc, &limits, AP_HAL::millis());
}

bool AP_VESCCAN_Driver::next_event(ap_vesc_event &event)
{
    WITH_SEMAPHORE(_sem);
    return ap_vesc_next_event(&_vesc, &event);
}

enum ap_vesc_alarm AP_VESCCAN_Driver::take_alarm()
{
    WITH_SEMAPHORE(_sem);
    return ap_vesc_alarm(ap_vesc_take_alarm(&_vesc));
}

bool AP_VESCCAN_Driver::motor(uint8_t n, ap_vesc_motor &m)
{
    WITH_SEMAPHORE(_sem);
    return ap_vesc_get_motor(&_vesc, n, AP_HAL::millis(), &m);
}

bool AP_VESCCAN_Driver::pack(uint8_t slot, ap_vesc_pack &p)
{
    WITH_SEMAPHORE(_sem);
    return ap_vesc_get_pack(&_vesc, slot, AP_HAL::millis(), &p);
}

bool AP_VESCCAN_Driver::total(ap_vesc_total &t)
{
    WITH_SEMAPHORE(_sem);
    return ap_vesc_get_total(&_vesc, AP_HAL::millis(), &t);
}

bool AP_VESCCAN_Driver::supply(ap_vesc_supply &s)
{
    WITH_SEMAPHORE(_sem);
    return ap_vesc_get_supply(&_vesc, &s);
}

bool AP_VESCCAN_Driver::may_arm(const ap_vesc_limits &limits, ap_vesc_check &check)
{
    WITH_SEMAPHORE(_sem);
    return ap_vesc_may_arm(&_vesc, &limits, AP_HAL::millis(), &check);
}

/*
  the pack opens its switch only after a second frame. The thread sends both
 */
enum ap_vesc_answer AP_VESCCAN_Driver::release_pack(uint8_t &id)
{
    WITH_SEMAPHORE(_sem);
    return ap_vesc_answer(ap_vesc_release(&_vesc, &id, AP_HAL::millis()));
}

void AP_VESCCAN_Driver::release_refused()
{
    WITH_SEMAPHORE(_sem);
    ap_vesc_release_refused(&_vesc);
}

enum ap_winch_answer AP_VESCCAN_Driver::winch_command(uint8_t action, float length, float rate)
{
    WITH_SEMAPHORE(_sem);
    return ap_winch_answer(ap_winch_command(&_vesc, action, length, rate, AP_HAL::millis()));
}

bool AP_VESCCAN_Driver::winch(ap_winch &w)
{
    WITH_SEMAPHORE(_sem);
    return ap_winch_get(&_vesc, AP_HAL::millis(), &w);
}

AP_VESCCAN *AP_VESCCAN::_singleton;

namespace AP {
AP_VESCCAN *vesccan()
{
    return AP_VESCCAN::get_singleton();
}
};

#endif  // AP_VESCCAN_ENABLED
