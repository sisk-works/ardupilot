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
  settings of the backup control in the IO processor of a Linux board. The IO
  processor flies the aircraft with its own IMU and RC receiver when the frames
  from the autopilot stop: the pilot has direct control of the surfaces, and
  without RC the wings stay level.

  This library copies the settings of the servos, of the RC input and of the
  motors into the IO processor, and gives it the attitude.
 */
#pragma once

#include "AP_BackupControl_config.h"

#if AP_BACKUPCONTROL_ENABLED

#include <AP_HAL_Linux/IOLink.h>
#include <AP_Param/AP_Param.h>

class AP_BackupControl {
public:
    AP_BackupControl();

    CLASS_NO_COPY(AP_BackupControl);

    static AP_BackupControl *get_singleton() { return _singleton; }

    static const struct AP_Param::GroupInfo var_info[];

    // called at 100Hz
    void update();

    bool pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const;

private:
    static AP_BackupControl *_singleton;

    AP_Int8 _enable;
    AP_Float _speed;
    AP_Float _pitch;
    AP_Float _roll_p;
    AP_Float _roll_i;
    AP_Float _roll_d;
    AP_Float _roll_limit;
    AP_Float _pitch_p;
    AP_Float _pitch_i;
    AP_Float _pitch_d;
    AP_Float _pitch_limit;
    AP_Float _yaw_d;
    AP_Float _rudder_mix;
    AP_Float _mix_gain;
    AP_Float _throttle_max;
    AP_Int8 _rc_protocol;
    AP_Int16 _rc_timeout_ms;
    AP_Int8 _safety_switch;

    // write one setting. A value that the IO processor does not permit stops the arming
    void set(uint8_t index, float value);
    void set_servos();
    void set_rc();
    void set_motors();
    void set_imu();
    void copy_settings();
    void report(const ap_link_status &status);

    uint8_t _count;
    int16_t _refused = -1;      // setting that is not permitted
    int16_t _new_refused = -1;
    bool _was_good;
    bool _was_backup;
};

namespace AP {
    AP_BackupControl *backupcontrol();
};

#endif  // AP_BACKUPCONTROL_ENABLED
