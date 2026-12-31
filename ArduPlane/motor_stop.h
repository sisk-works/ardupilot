#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_VESCCAN/AP_VESCCAN_config.h>

#if AP_VESCCAN_ENABLED

/*
  Reaction to the stop of one of two motors, for example when the line of the
  winch gets into a propeller. AP_VESCCAN finds the stop.
 */
class MotorStop
{
public:
    MotorStop();
    CLASS_NO_COPY(MotorStop);

    static const struct AP_Param::GroupInfo var_info[];

    // after the mode set the demands for the attitude, on each loop
    void update();

    // the stopped motor has no throttle until the next arm command
    void mix(float &left, float &right) const;

    // % of the throttle for the live motor
    void throttle_limits(int8_t &min_throttle, int8_t &max_throttle);

    // add the rudder against the yaw of the live motor
    void add_rudder() const;

    // the reaction flies the aircraft
    bool active() const { return live != 0 && reacts; }

private:
    AP_Float bank_deg;
    AP_Float speed;
    AP_Int8 throttle;
    AP_Int8 rudder;
    AP_Float time_s;

    // the first part: the reaction has the attitude
    bool holds_attitude() const;

    int8_t live;            // side of the motor that works: 1 right, -1 left, 0 both
    bool found;             // one motor stopped
    bool reacts;            // the autopilot had the throttle at the stop
    uint32_t start_ms;
    float limit;            // % of the throttle
};

#endif  // AP_VESCCAN_ENABLED
