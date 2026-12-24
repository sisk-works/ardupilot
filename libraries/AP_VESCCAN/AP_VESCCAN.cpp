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

#include <AP_BoardConfig/AP_BoardConfig.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>
#if HAL_LINUX_IOLINK_ENABLED
#include <AP_HAL_Linux/IOLink.h>
#endif

extern const AP_HAL::HAL &hal;

// a motor controller sends its status at 50Hz
#define MOTOR_SILENT_MS 1000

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

    auto *driver = NEW_NOTHROW AP_VESCCAN_Driver(*this);
    if (driver == nullptr || !driver->start()) {
        AP_BoardConfig::allocation_error("VESC driver");
    }
    _driver = driver;
}

bool AP_VESCCAN::is_current_mode() const
{
    return _mode == VESC_CURRENT || _mode == VESC_CURRENT_REL;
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
    const bool armed = hal.util->get_soft_armed() &&
                       hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED;
    driver->set_throttle(values, _num_motors, armed);
}

bool AP_VESCCAN::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    auto *driver = _driver.load();
    if (driver == nullptr) {
        if (_motor_mask != 0) {
            hal.util->snprintf(failure_msg, failure_msg_len, "VESC: no CAN port has the protocol");
            return false;
        }
        return true;
    }
    if (driver->release_active()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: a battery pack is being released");
        return false;
    }
    if (_num_motors == 0) {
        return true;
    }
    if ((_mode == VESC_CURRENT || _mode == VESC_ERPM) && !is_positive(_scale)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: set VESC_SCALE");
        return false;
    }
    if (driver->sender() == AP_MOTORS_WAIT) {
        hal.util->snprintf(failure_msg, failure_msg_len, "VESC: another node commands the motors");
        return false;
    }
    for (uint8_t i=0; i<_num_motors; i++) {
        vesc_motor m;
        if (!driver->motor(motor_id(i), m) || m.age_status > MOTOR_SILENT_MS) {
            hal.util->snprintf(failure_msg, failure_msg_len, "VESC: motor %u (ID %u) is silent",
                               unsigned(i + 1), unsigned(motor_id(i)));
            return false;
        }
    }
    return true;
}

bool AP_VESCCAN::release_pack(uint8_t id)
{
    auto *driver = _driver.load();
    if (driver == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pack %u: no VESC bus", unsigned(id));
        return false;
    }
    if (hal.util->get_soft_armed() && (_options & uint8_t(Option::RELEASE_WHEN_ARMED)) == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pack %u: no release when armed", unsigned(id));
        return false;
    }
    if (!driver->release_pack(id)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pack %u: release refused, no other pack", unsigned(id));
        return false;
    }
    return true;
}

AP_VESCCAN_Driver::AP_VESCCAN_Driver(const AP_VESCCAN &front) :
    CANSensor("vesc-rx"),
    _front(front)
{
}

bool AP_VESCCAN_Driver::start()
{
    if (!ap_rust_abi_ok() || !vesc_bus_init(&_bus) || !ap_motors_init(&_motors)) {
        return false;
    }
    uint8_t ids[16];
    const uint8_t count = MIN(_front.num_motors(), ARRAY_SIZE(ids));
    for (uint8_t i=0; i<count; i++) {
        ids[i] = _front.motor_id(i);
    }
    ap_motors_configure(&_motors, _front.command_mode(), _front.command_scale(), ids, count);

    register_driver(AP_CAN::Protocol::VESC);
    return hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_VESCCAN_Driver::loop, void), "vesc-tx", 2048,
                                        AP_HAL::Scheduler::PRIORITY_CAN, 0);
}

void AP_VESCCAN_Driver::set_throttle(const float *values, uint8_t count, bool armed)
{
    ap_motors_set(&_motors, values, count, armed, AP_HAL::micros64());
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
    while (true) {
        next_us += period_us;
        const uint64_t now_us = AP_HAL::micros64();
        if (next_us > now_us) {
            hal.scheduler->delay_microseconds(next_us - now_us);
        } else {
            next_us = now_us;
        }
        send_motors(AP_HAL::micros64());
        poll_release();
    }
}

void AP_VESCCAN_Driver::send_motors(uint64_t now_us)
{
#if HAL_LINUX_IOLINK_ENABLED
    const enum ap_motors_link link = Linux::IOLink::get().motors_link();
#else
    const enum ap_motors_link link = AP_MOTORS_NO_IO_PROCESSOR;
#endif
    _sender = ap_motors_sender(&_motors, link, now_us);
    if (_sender != AP_MOTORS_WE_SEND) {
        return;
    }
    vesc_frame frame;
    for (uint8_t i=0; ap_motors_frame(&_motors, i, now_us, &frame); i++) {
        send(frame);
    }
}

bool AP_VESCCAN_Driver::send(const vesc_frame &frame)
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
    ap_motors_on_frame(&_motors, eid, AP_HAL::micros64());
    {
        WITH_SEMAPHORE(_sem);
        if (!vesc_bus_receive(&_bus, eid, frame.data, frame.dlc, AP_HAL::millis())) {
            return;
        }
    }
    const uint8_t id = eid & 0xFF;
    const uint8_t command = (eid >> 8) & 0xFF;
    for (uint8_t i=0; i<_front.num_motors(); i++) {
        if (_front.motor_id(i) != id) {
            continue;
        }
        if (command == VESC_STATUS && (_heard & (1U << i)) == 0) {
            _heard |= 1U << i;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VESC: motor %u (ID %u) found", unsigned(i + 1), unsigned(id));
        }
#if HAL_WITH_ESC_TELEM
        update_telemetry(i, command);
#endif
    }
}

#if HAL_WITH_ESC_TELEM
void AP_VESCCAN_Driver::update_telemetry(uint8_t n, uint8_t command)
{
    vesc_motor m;
    if (!motor(_front.motor_id(n), m)) {
        return;
    }
    const uint8_t channel = _front.motor_channel(n);
    TelemetryData t {};
    switch (command) {
    case VESC_STATUS:
        update_rpm(channel, float(m.erpm) / _front.pole_pairs());
        break;
    case VESC_STATUS_4:
        t.temperature_cdeg = m.temp_fet * 100;
        t.motor_temp_cdeg = m.temp_motor * 100;
        t.current = m.current_in;
        update_telem_data(channel, t, TelemetryType::TEMPERATURE | TelemetryType::MOTOR_TEMPERATURE | TelemetryType::CURRENT);
        break;
    case VESC_STATUS_5:
        t.voltage = m.v_in;
        update_telem_data(channel, t, TelemetryType::VOLTAGE);
        break;
    }
}
#endif  // HAL_WITH_ESC_TELEM

bool AP_VESCCAN_Driver::motor(uint8_t id, vesc_motor &m)
{
    WITH_SEMAPHORE(_sem);
    return vesc_bus_motor(&_bus, id, AP_HAL::millis(), &m);
}

bool AP_VESCCAN_Driver::pack(uint8_t id, vesc_pack &p)
{
    WITH_SEMAPHORE(_sem);
    for (uint8_t i=0; vesc_bus_pack(&_bus, i, AP_HAL::millis(), &p); i++) {
        if (p.id == id) {
            return true;
        }
    }
    return false;
}

bool AP_VESCCAN_Driver::total(vesc_total &t)
{
    WITH_SEMAPHORE(_sem);
    return vesc_bus_total(&_bus, AP_HAL::millis(), &t);
}

bool AP_VESCCAN_Driver::release_active()
{
    WITH_SEMAPHORE(_sem);
    const uint8_t step = vesc_bus_release_step(&_bus);
    return step == VESC_RELEASE_LEAVING || step == VESC_RELEASE_OPENING;
}

/*
  the pack opens its switch only after a second frame. poll_release() sends it
 */
bool AP_VESCCAN_Driver::release_pack(uint8_t id)
{
    vesc_frame frame;
    {
        WITH_SEMAPHORE(_sem);
        if (!vesc_bus_release_request(&_bus, id, AP_HAL::millis(), &frame)) {
            return false;
        }
        _release_id = id;
    }
    send(frame);
    return true;
}

void AP_VESCCAN_Driver::poll_release()
{
    vesc_frame frame;
    bool have_frame;
    uint8_t id, step, last_step;
    {
        WITH_SEMAPHORE(_sem);
        have_frame = vesc_bus_release_poll(&_bus, AP_HAL::millis(), &frame);
        id = _release_id;
        last_step = _release_step;
        step = _release_step = vesc_bus_release_step(&_bus);
    }
    if (have_frame) {
        send(frame);
    }
    if (step == last_step) {
        return;
    }
    switch (step) {
    case VESC_RELEASE_LEAVING:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Pack %u: leaves the bus", unsigned(id));
        break;
    case VESC_RELEASE_DONE:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Pack %u: released, remove it", unsigned(id));
        break;
    case VESC_RELEASE_FAILED:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pack %u: release failed", unsigned(id));
        break;
    }
}

AP_VESCCAN *AP_VESCCAN::_singleton;

namespace AP {
AP_VESCCAN *vesccan()
{
    return AP_VESCCAN::get_singleton();
}
};

#endif  // AP_VESCCAN_ENABLED
