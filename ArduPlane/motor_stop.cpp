#include "Plane.h"

#if AP_VESCCAN_ENABLED

/*
  One motor of two stopped. The other one turns the aircraft to the dead side,
  and at low speed the rudder and the ailerons are not enough for full thrust.
  So: let the line of the winch go, flaps up, a limit for the live motor, some
  bank to its side, and the pitch holds the speed. Then the aircraft returns.

  This is code and not a script: a script runs after the main loop when there
  is time left, it stops at an error or without memory, and it can only move
  the sticks.
 */

// parts of the largest travel of the ailerons or the rudder. Above it the live motor gets less throttle
static constexpr float CONTROL_USED = 0.9;
// % of the throttle for each second
static constexpr float LESS = 200;
static constexpr float MORE = 30;
static constexpr float LEAST = 25;

const AP_Param::GroupInfo MotorStop::var_info[] = {
    // @Param: BANK
    // @DisplayName: Motor stop bank angle
    // @Description: Bank angle to the side of the live motor after the stop of one of two VESC motors. The throttle outputs must have the functions 73 and 74. 0 switches the reaction off, then there is only a message
    // @Units: deg
    // @Range: 0 10
    // @User: Standard
    AP_GROUPINFO_FLAGS("BANK", 1, MotorStop, bank_deg, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: SPD
    // @DisplayName: Motor stop airspeed
    // @Description: The pitch holds this airspeed for MSTOP_TIME after the stop of a motor. 0 is AIRSPEED_CRUISE
    // @Units: m/s
    // @Range: 0 50
    // @User: Standard
    AP_GROUPINFO("SPD", 2, MotorStop, speed, 0),

    // @Param: THR
    // @DisplayName: Motor stop first throttle
    // @Description: Limit for the throttle of the live motor directly after the stop of the other one. It gets lower when the ailerons or the rudder are near their end, and higher when they are not
    // @Units: %
    // @Range: 25 100
    // @User: Standard
    AP_GROUPINFO("THR", 3, MotorStop, throttle, 75),

    // @Param: RUD
    // @DisplayName: Motor stop rudder
    // @Description: Rudder against the yaw of the live motor, for full throttle at MSTOP_SPD. The value changes with the square of the throttle, as the thrust nearly does, and with 1 / the square of the airspeed. 0 leaves the rudder to the yaw controller
    // @Units: %
    // @Range: 0 100
    // @User: Standard
    AP_GROUPINFO("RUD", 4, MotorStop, rudder, 0),

    // @Param: TIME
    // @DisplayName: Motor stop time
    // @Description: Time with the bank angle, the airspeed and the throttle of these parameters. Then the mode flies the aircraft
    // @Units: s
    // @Range: 1 30
    // @User: Standard
    AP_GROUPINFO("TIME", 5, MotorStop, time_s, 10),

    // @Param: BANK_MAX
    // @DisplayName: Motor stop largest bank angle
    // @Description: Limit for the bank angle in modes with automatic throttle, from the stop of a motor to the disarm. One motor has less thrust for the drag of a turn. ROLL_LIMIT_DEG applies when it is less. 0 is no other limit than ROLL_LIMIT_DEG
    // @Units: deg
    // @Range: 0 45
    // @User: Standard
    AP_GROUPINFO("BANK_MAX", 6, MotorStop, bank_max_deg, 20),

    AP_GROUPEND
};

MotorStop::MotorStop()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool MotorStop::holds_attitude() const
{
    return active() && (no_return != nullptr || AP_HAL::millis() - start_ms < time_s * 1000) &&
           plane.control_mode->does_auto_throttle() && !plane.landing.is_on_approach() && !plane.landing.is_flaring() &&
           !plane.power_loss.motors_locked;
}

void MotorStop::limit_roll(int32_t &roll_limit_cd) const
{
    if (found && is_positive(bank_max_deg) && plane.control_mode->does_auto_throttle()) {
        roll_limit_cd = MIN(roll_limit_cd, int32_t(bank_max_deg * 100));
    }
}

/*
  a mode for two motors must not get the aircraft back without a word: without
  the return the attitude of the reaction stays, until the return works or
  somebody changes the mode
 */
void MotorStop::start_return()
{
    const Mode *mode = plane.control_mode;
    return_ms = AP_HAL::millis();
    if (plane.set_mode(plane.mode_rtl, ModeReason::MOTOR_STOP)) {
        no_return = nullptr;
        return;
    }
    if (no_return == nullptr) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Motor stop: no RTL, flies straight, change mode");
    }
    no_return = mode;
}

void MotorStop::update()
{
    auto *vesc = AP::vesccan();
    ap_vesc_supply supply;
    if (!plane.arming.is_armed() || !is_positive(bank_deg) || vesc == nullptr || !vesc->supply(supply)) {
        found = false;
        live = 0;
        no_return = nullptr;
        return;
    }
    if (!found && supply.stopped <= 1 && plane.is_flying()) {
        found = true;
        switch (SRV_Channels::channel_function(vesc->motor_channel(supply.stopped))) {
        case SRV_Channel::k_throttleLeft:
            live = 1;
            break;
        case SRV_Channel::k_throttleRight:
            live = -1;
            break;
        default:
            live = 0;
            break;
        }
        start_ms = AP_HAL::millis();
        limit = constrain_float(throttle, LEAST, 100);
        // a pilot keeps the throttle
        reacts = plane.control_mode->does_auto_throttle();
        const bool line = vesc->release_line();
        gcs().send_text(MAV_SEVERITY_CRITICAL, "%s motor stopped%s", live == 0 ? "One" : (live > 0 ? "Left" : "Right"),
                        line ? ", line released" : "");
        if (active() && plane.flight_stage != AP_FixedWing::FlightStage::LAND && !plane.mission.get_in_landing_sequence_flag()) {
            start_return();
        }
    }
    if (no_return != nullptr) {
        // the end of a fence breach also changes the mode, but this is not a decision of a person
        if (plane.control_mode != no_return && plane.control_mode_reason != ModeReason::FENCE_RETURN_PREVIOUS_MODE) {
            no_return = nullptr;
        } else if (AP_HAL::millis() - return_ms >= 1000) {
            start_return();
        }
    }
    if (!holds_attitude()) {
        return;
    }
    plane.nav_roll_cd = live * bank_deg * 100;
    const float target = is_positive(speed) ? speed.get() : float(plane.aparm.airspeed_cruise);
    float airspeed;
    if (plane.ahrs.airspeed_EAS(airspeed)) {
        plane.nav_pitch_cd = constrain_float(4 + 2 * (airspeed - target), -8, 10) * 100;
    }
}

void MotorStop::mix(float &left, float &right) const
{
    if (live > 0) {
        left = 0;
    } else if (live < 0) {
        right = 0;
    }
}

void MotorStop::throttle_limits(int8_t &min_throttle, int8_t &max_throttle)
{
    if (!active() || !plane.control_mode->does_auto_throttle()) {
        return;
    }
    const float used = MAX(fabsf(SRV_Channels::get_output_scaled(SRV_Channel::k_aileron)),
                           fabsf(SRV_Channels::get_output_scaled(SRV_Channel::k_rudder))) / SERVO_MAX;
    limit += (used > CONTROL_USED ? -LESS : MORE) * plane.G_Dt;
    limit = constrain_float(limit, LEAST, 100);
    max_throttle = MIN(max_throttle, int8_t(limit));
    if (holds_attitude()) {
        min_throttle = max_throttle;
    }
}

void MotorStop::add_rudder() const
{
    float airspeed;
    if (!active() || !plane.control_mode->does_auto_throttle() || !plane.ahrs.airspeed_EAS(airspeed)) {
        return;
    }
    const float target = is_positive(speed) ? speed.get() : float(plane.aparm.airspeed_cruise);
    // the moment of the rudder grows with the square of the airspeed
    const float scale = constrain_float(sq(target / MAX(airspeed, 1)), 0, 4);
    // the output of the last loop has all limits, k_throttle has not at this place
    const float throttle_out = SRV_Channels::get_output_scaled(live > 0 ? SRV_Channel::k_throttleRight : SRV_Channel::k_throttleLeft);
    // the thrust grows nearly with the square of the duty cycle
    const float part = rudder * 0.01f * sq(throttle_out * 0.01f) * scale;
    // the live motor at the right side turns the nose to the left
    const float value = SRV_Channels::get_output_scaled(SRV_Channel::k_rudder) + live * part * SERVO_MAX;
    SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, constrain_float(value, -SERVO_MAX, SERVO_MAX));
}

#endif  // AP_VESCCAN_ENABLED
