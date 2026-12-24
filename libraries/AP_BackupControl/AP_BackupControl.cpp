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

#include "AP_BackupControl.h"

#if AP_BACKUPCONTROL_ENABLED

#include <AP_AdvancedFailsafe/AP_AdvancedFailsafe.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Math/AP_Math.h>
#include <AP_RCMapper/AP_RCMapper.h>
#include <AP_VESCCAN/AP_VESCCAN.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>
#include <SRV_Channel/SRV_Channel.h>

extern const AP_HAL::HAL &hal;

// rotation of the IMU of the IO processor on the board
#ifndef HAL_IOLINK_IMU_ROTATION
#define HAL_IOLINK_IMU_ROTATION ROTATION_NONE
#endif

// the other vehicles do not link AP_AdvancedFailsafe
#define BACKUP_HAVE_AFS (AP_ADVANCEDFAILSAFE_ENABLED && \
                         (APM_BUILD_TYPE(APM_BUILD_ArduPlane) || APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_Rover)))

// index of each setting, see AP_HAL_Linux/rust/io-link/src/params.rs
enum Setting : uint8_t {
    IMU_ROLL = 1,
    IMU_PITCH = 2,
    IMU_YAW = 3,
    GLIDE_SPEED = 4,
    GLIDE_PITCH = 5,
    ROLL_P = 6,
    ROLL_D = 7,
    ROLL_I = 8,
    PITCH_P = 9,
    PITCH_D = 10,
    PITCH_I = 11,
    YAW_D = 12,
    ROLL_LIMIT = 13,
    PITCH_LIMIT = 14,
    RC_TIMEOUT = 15,
    RC_ROLL_CHANNEL = 16,
    RC_PITCH_CHANNEL = 17,
    RC_THROTTLE_CHANNEL = 18,
    RC_YAW_CHANNEL = 19,
    RC_REVERSE = 20,
    RC_MIN = 21,
    RC_TRIM = 22,
    RC_MAX = 23,
    RC_PROTOCOL = 25,
    SAFETY_SWITCH = 27,
    MOTOR_COUNT = 30,
    MOTOR_MODE = 31,
    MOTOR_MAX = 32,
    MOTOR_ID_FIRST = 34,
    HEATER_TARGET = 42,
    MIX_GAIN = 48,
    RUDDER_MIX = 49,
    SERVO_FIRST = 64,   // for each servo: function, minimum, trim, maximum, reversed
};
#define SETTINGS_PER_SERVO 5
#define NUM_SERVOS 16
#define NUM_MOTORS 8

// what an output does in backup control
enum class BackupFunction : uint8_t {
    HOLD = 0,           // keep the last pulse
    AILERON = 1,
    ELEVATOR = 2,
    RUDDER = 3,
    THROTTLE = 4,
    VTAIL_LEFT = 5,
    VTAIL_RIGHT = 6,
    ELEVON_LEFT = 7,
    ELEVON_RIGHT = 8,
    OFF = 10,           // no pulse
};

const AP_Param::GroupInfo AP_BackupControl::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Backup control
    // @Description: The IO processor flies the aircraft when the autopilot stops in flight. The pilot then has direct control of the surfaces and of the motors. Without RC the motors stop and the wings stay level
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, AP_BackupControl, _enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: SPD
    // @DisplayName: Backup control airspeed
    // @Description: Airspeed for the best glide. The backup control has no airspeed sensor and uses this value to correct its accelerometer in turns
    // @Units: m/s
    // @Range: 5 100
    // @User: Standard
    AP_GROUPINFO("SPD", 2, AP_BackupControl, _speed, 18),

    // @Param: PITCH
    // @DisplayName: Backup control pitch angle
    // @Description: Pitch angle for the best glide without RC
    // @Units: deg
    // @Range: -20 20
    // @User: Standard
    AP_GROUPINFO("PITCH", 3, AP_BackupControl, _pitch, -2),

    // @Param: RLL_P
    // @DisplayName: Backup control roll angle gain
    // @Description: Aileron for a roll angle, 1 is full deflection for one radian
    // @Range: 0 5
    // @User: Advanced
    AP_GROUPINFO("RLL_P", 4, AP_BackupControl, _roll_p, 0.8),

    // @Param: RLL_I
    // @DisplayName: Backup control roll integral gain
    // @Description: Aileron for the integral of the roll angle
    // @Range: 0 2
    // @User: Advanced
    AP_GROUPINFO("RLL_I", 5, AP_BackupControl, _roll_i, 0.05),

    // @Param: RLL_D
    // @DisplayName: Backup control roll rate gain
    // @Description: Aileron for a roll rate, 1 is full deflection for one radian per second
    // @Range: 0 2
    // @User: Advanced
    AP_GROUPINFO("RLL_D", 6, AP_BackupControl, _roll_d, 0.1),

    // @Param: RLL_LIM
    // @DisplayName: Backup control aileron limit
    // @Description: Largest aileron deflection without RC, 1 is full deflection
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("RLL_LIM", 7, AP_BackupControl, _roll_limit, 0.8),

    // @Param: PIT_P
    // @DisplayName: Backup control pitch angle gain
    // @Description: Elevator for a pitch angle error, 1 is full deflection for one radian
    // @Range: 0 5
    // @User: Advanced
    AP_GROUPINFO("PIT_P", 8, AP_BackupControl, _pitch_p, 1.0),

    // @Param: PIT_I
    // @DisplayName: Backup control pitch integral gain
    // @Description: Elevator for the integral of the pitch angle error
    // @Range: 0 2
    // @User: Advanced
    AP_GROUPINFO("PIT_I", 9, AP_BackupControl, _pitch_i, 0.1),

    // @Param: PIT_D
    // @DisplayName: Backup control pitch rate gain
    // @Description: Elevator for a pitch rate, 1 is full deflection for one radian per second
    // @Range: 0 2
    // @User: Advanced
    AP_GROUPINFO("PIT_D", 10, AP_BackupControl, _pitch_d, 0.15),

    // @Param: PIT_LIM
    // @DisplayName: Backup control elevator limit
    // @Description: Largest elevator deflection without RC, 1 is full deflection
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("PIT_LIM", 11, AP_BackupControl, _pitch_limit, 0.4),

    // @Param: YAW_D
    // @DisplayName: Backup control yaw rate gain
    // @Description: Rudder for a yaw rate, 1 is full deflection for one radian per second
    // @Range: 0 2
    // @User: Advanced
    AP_GROUPINFO("YAW_D", 12, AP_BackupControl, _yaw_d, 0.1),

    // @Param: RUD_MIX
    // @DisplayName: Backup control rudder mix
    // @Description: Rudder for the aileron deflection
    // @Range: -1 1
    // @User: Advanced
    AP_GROUPINFO("RUD_MIX", 13, AP_BackupControl, _rudder_mix, 0),

    // @Param: MIX_GAIN
    // @DisplayName: Backup control mixing gain
    // @Description: Gain of each input of an elevon or V-tail output. Use the value of MIXING_GAIN
    // @Range: 0 1.5
    // @User: Advanced
    AP_GROUPINFO("MIX_GAIN", 14, AP_BackupControl, _mix_gain, 0.5),

    // @Param: THR_MAX
    // @DisplayName: Backup control maximum motor command
    // @Description: Command to the motor controllers on the CAN bus at full throttle
    // @Range: 0 1
    // @User: Standard
    AP_GROUPINFO("THR_MAX", 15, AP_BackupControl, _throttle_max, 0.95),

    // @Param: RC_PROT
    // @DisplayName: RC protocol of the IO processor
    // @Description: Protocol of the RC receiver at the IO processor. This applies also when the autopilot flies
    // @Values: 0:Automatic,1:CRSF,2:SBUS
    // @User: Standard
    AP_GROUPINFO("RC_PROT", 16, AP_BackupControl, _rc_protocol, 0),

    // @Param: RC_TOUT
    // @DisplayName: Backup control RC timeout
    // @Description: The backup control keeps the wings level after this time without RC
    // @Units: ms
    // @Range: 50 2000
    // @User: Advanced
    AP_GROUPINFO("RC_TOUT", 17, AP_BackupControl, _rc_timeout_ms, 500),

    // @Param: SAFE_SW
    // @DisplayName: Safety switch at the IO processor
    // @Description: Set this to 0 when no safety switch is installed. The outputs then start when the autopilot permits them
    // @Values: 0:Not installed,1:Installed
    // @User: Standard
    AP_GROUPINFO("SAFE_SW", 18, AP_BackupControl, _safety_switch, 1),

    AP_GROUPEND
};

AP_BackupControl::AP_BackupControl()
{
    AP_Param::setup_object_defaults(this, var_info);
    _singleton = this;
}

void AP_BackupControl::set(uint8_t index, float value)
{
    if (!Linux::IOLink::get().set_param(index, value) && _new_refused < 0) {
        _new_refused = index;
    }
}

static BackupFunction backup_function(SRV_Channel::Function function)
{
    switch (function) {
    case SRV_Channel::k_aileron:
    case SRV_Channel::k_aileron_with_input:
    case SRV_Channel::k_flaperon_left:
    case SRV_Channel::k_flaperon_right:
        return BackupFunction::AILERON;
    case SRV_Channel::k_elevator:
    case SRV_Channel::k_elevator_with_input:
        return BackupFunction::ELEVATOR;
    case SRV_Channel::k_rudder:
    case SRV_Channel::k_steering:
        return BackupFunction::RUDDER;
    case SRV_Channel::k_throttle:
    case SRV_Channel::k_throttleLeft:
    case SRV_Channel::k_throttleRight:
        return BackupFunction::THROTTLE;
    case SRV_Channel::k_vtail_left:
        return BackupFunction::VTAIL_LEFT;
    case SRV_Channel::k_vtail_right:
        return BackupFunction::VTAIL_RIGHT;
    case SRV_Channel::k_elevon_left:
        return BackupFunction::ELEVON_LEFT;
    case SRV_Channel::k_elevon_right:
        return BackupFunction::ELEVON_RIGHT;
    default:
        break;
    }
    // the motors of a multicopter or of a VTOL aircraft can not fly without the autopilot
    return SRV_Channel::is_motor(function) ? BackupFunction::OFF : BackupFunction::HOLD;
}

void AP_BackupControl::set_servos()
{
    for (uint8_t i=0; i<NUM_SERVOS; i++) {
        const SRV_Channel *c = SRV_Channels::srv_channel(i);
        if (c == nullptr) {
            continue;
        }
        const uint8_t index = SERVO_FIRST + i * SETTINGS_PER_SERVO;
        set(index, uint8_t(backup_function(c->get_function())));
        set(index + 1, c->get_output_min());
        set(index + 2, c->get_trim());
        set(index + 3, c->get_output_max());
        set(index + 4, c->get_reversed());
    }
}

void AP_BackupControl::set_rc()
{
#if AP_RCMAPPER_ENABLED
    const RCMapper *map = AP::rcmap();
    if (map == nullptr) {
        return;
    }
    const uint8_t channels[] { map->roll(), map->pitch(), map->throttle(), map->yaw() };
    uint8_t reversed = 0;
    for (uint8_t i=0; i<ARRAY_SIZE(channels); i++) {
        set(RC_ROLL_CHANNEL + i, channels[i]);
        const RC_Channel *c = channels[i] > 0 ? rc().channel(channels[i] - 1) : nullptr;
        if (c == nullptr) {
            continue;
        }
        if (c->get_reverse()) {
            reversed |= 1U << i;
        }
        if (i == 0) {
            // the IO processor has one set of limits for all channels
            set(RC_MIN, c->get_radio_min());
            set(RC_TRIM, c->get_radio_trim());
            set(RC_MAX, c->get_radio_max());
        }
    }
    set(RC_REVERSE, reversed);
#endif
    set(RC_PROTOCOL, _rc_protocol);
    set(RC_TIMEOUT, _rc_timeout_ms);
}

void AP_BackupControl::set_motors()
{
    uint8_t count = 0;
#if AP_VESCCAN_ENABLED
    const AP_VESCCAN *vesc = AP::vesccan();
    if (vesc != nullptr) {
        count = MIN(vesc->num_motors(), NUM_MOTORS);
        for (uint8_t i=0; i<count; i++) {
            set(MOTOR_ID_FIRST + i, vesc->motor_id(i));
        }
        set(MOTOR_MODE, vesc->is_current_mode());
    }
#endif
    set(MOTOR_COUNT, count);
    set(MOTOR_MAX, _throttle_max);
}

void AP_BackupControl::set_imu()
{
    float orientation = 0;
    IGNORE_RETURN(AP_Param::get("AHRS_ORIENTATION", orientation));
    // the columns are the axes of the sensor in the body frame
    Matrix3f m;
    Vector3f axes[3] { {1, 0, 0}, {0, 1, 0}, {0, 0, 1} };
    for (uint8_t i=0; i<3; i++) {
        axes[i].rotate(HAL_IOLINK_IMU_ROTATION);
        axes[i].rotate((enum Rotation)int(orientation));
        m.a[i] = axes[i].x;
        m.b[i] = axes[i].y;
        m.c[i] = axes[i].z;
    }
    float roll, pitch, yaw;
    m.to_euler(&roll, &pitch, &yaw);
    // whole tenths, so that rounding does not give a new value
    set(IMU_ROLL, roundf(degrees(roll) * 10) * 0.1f);
    set(IMU_PITCH, roundf(degrees(pitch) * 10) * 0.1f);
    set(IMU_YAW, roundf(degrees(yaw) * 10) * 0.1f);

    const int8_t target = Linux::IOLink::get().heater_target();
    if (target >= 0) {
        set(HEATER_TARGET, target);
    }
}

/*
  copy all settings. The link writes them to the IO processor only when one of
  them changed
 */
void AP_BackupControl::copy_settings()
{
    _new_refused = -1;
    set(GLIDE_SPEED, _speed);
    set(GLIDE_PITCH, _pitch);
    set(ROLL_P, _roll_p);
    set(ROLL_I, _roll_i);
    set(ROLL_D, _roll_d);
    set(ROLL_LIMIT, _roll_limit);
    set(PITCH_P, _pitch_p);
    set(PITCH_I, _pitch_i);
    set(PITCH_D, _pitch_d);
    set(PITCH_LIMIT, _pitch_limit);
    set(YAW_D, _yaw_d);
    set(RUDDER_MIX, _rudder_mix);
    set(MIX_GAIN, _mix_gain);
    set(SAFETY_SWITCH, _safety_switch);
    set_servos();
    set_rc();
    set_motors();
    set_imu();
    _refused = _new_refused;
    Linux::IOLink::get().commit_params();
}

void AP_BackupControl::update()
{
    auto &link = Linux::IOLink::get();

    Quaternion attitude;
    if (AP::ahrs().get_quaternion(attitude)) {
        link.set_attitude(attitude);
    }

    uint16_t flags = 0;
    if (_enable) {
        flags |= AP_LINK_BACKUP_PERMITTED;
    }
    if (link.heater_target() >= 0) {
        flags |= AP_LINK_HEATER_ENABLE;
    }
#if BACKUP_HAVE_AFS
    AP_AdvancedFailsafe *afs = AP::advancedfailsafe();
    if (afs != nullptr && afs->should_crash_vehicle()) {
        flags |= AP_LINK_FLIGHT_TERMINATION;
    }
#endif
    link.set_vehicle_flags(flags);

    if (++_count >= 100) {
        _count = 0;
        if (!hal.util->get_soft_armed()) {
            copy_settings();
        }
    }
    if (_count % 10 == 0) {
        report(link.status());
    }
}

void AP_BackupControl::report(const ap_link_status &status)
{
    if (status.good != _was_good) {
        _was_good = status.good;
        if (_was_good) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "IO processor: link good");
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "IO processor: link lost");
        }
    }
    if (status.backup_active != _was_backup) {
        _was_backup = status.backup_active;
        if (_was_backup) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Backup control active");
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Backup control ended");
        }
    }
}

/*
  message about a setting that is not permitted
 */
static void setting_failure(uint8_t index, char *failure_msg, uint8_t failure_msg_len)
{
    if (index >= SERVO_FIRST + NUM_SERVOS * SETTINGS_PER_SERVO) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Backup: the settings are not equal");
    } else if (index >= SERVO_FIRST) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Backup: SERVO%u limits not permitted",
                           (index - SERVO_FIRST) / SETTINGS_PER_SERVO + 1U);
    } else {
        hal.util->snprintf(failure_msg, failure_msg_len, "Backup: setting %u not permitted", unsigned(index));
    }
}

bool AP_BackupControl::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    const ap_link_status s = Linux::IOLink::get().status();
    if (!s.good) {
        hal.util->snprintf(failure_msg, failure_msg_len, "IO processor: no link");
        return false;
    }
    if (!s.heard) {
        hal.util->snprintf(failure_msg, failure_msg_len, "IO processor: receives nothing");
        return false;
    }
    if (!_enable) {
        return true;
    }
    if (_refused >= 0) {
        setting_failure(_refused, failure_msg, failure_msg_len);
        return false;
    }
    switch (s.sync_state) {
    case AP_LINK_SYNC_READY:
        break;
    case AP_LINK_SYNC_REFUSED:
        setting_failure(s.sync_index, failure_msg, failure_msg_len);
        return false;
    case AP_LINK_SYNC_WRONG_VERSION:
        hal.util->snprintf(failure_msg, failure_msg_len, "Backup: update the IO firmware");
        return false;
    default:
        hal.util->snprintf(failure_msg, failure_msg_len, "Backup: settings not written");
        return false;
    }
    if (!s.saved) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Backup: settings not saved");
        return false;
    }
    ap_link_data data;
    if (!Linux::IOLink::get().read(data) || (data.flags & AP_LINK_IMU_GOOD) == 0) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Backup: IMU not good");
        return false;
    }
    return true;
}

AP_BackupControl *AP_BackupControl::_singleton;

namespace AP {
AP_BackupControl *backupcontrol()
{
    return AP_BackupControl::get_singleton();
}
};

#endif  // AP_BACKUPCONTROL_ENABLED
