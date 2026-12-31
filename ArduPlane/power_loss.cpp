#include "Plane.h"

#if AP_VESCCAN_ENABLED

/*
  The motors get their power from a bus that can fail and come back: battery
  packs that are replaced in flight. A bus without power stops the motors at
  once, also on the PWM outputs. They start again without the operator only in
  flight. On the ground a person can be near the propellers, so they need a new
  arm command.
 */

// a bus with less doubt than is_flying(): somebody can carry or pull the
// aircraft, or the wind can blow at the airspeed sensor
bool Plane::power_loss_in_flight()
{
    float airspeed_eas;
    if (ahrs.airspeed_EAS(airspeed_eas) && airspeed_eas < 0.75f * MAX(aparm.airspeed_min, 2)) {
        return false;
    }
    return is_flying() && !landing.is_flaring() &&
           (gps.ground_speed() >= 5 || fabsf(relative_altitude) >= 10);
}

void Plane::update_power_loss()
{
    const auto *vesc = AP::vesccan();
    ap_vesc_supply supply;
    if (!arming.is_armed() || vesc == nullptr || !vesc->supply(supply)) {
        power_loss = {};
        return;
    }
    power_loss.dead = supply.dead;
    if (supply.dead_now) {
        if (!power_loss.motors_locked) {
            power_loss.motors_locked = true;
            power_loss.start_ms = AP_HAL::millis();
        }
    } else if (power_loss.motors_locked && power_loss_in_flight()) {
        power_loss.motors_locked = false;
        gcs().send_text(MAV_SEVERITY_NOTICE, "Bus has power, motors on");
    }
}

/*
  The disarm of a landing is a part of NAV_LAND. Without power the aircraft can
  come down before it.
 */
void Plane::disarm_after_power_loss()
{
    const uint32_t delay_ms = landing.get_disarm_delay() * 1000UL;
    const uint32_t now_ms = AP_HAL::millis();
    if (!power_loss.motors_locked || delay_ms == 0 || is_flying() ||
        now_ms - auto_state.last_flying_ms < delay_ms || now_ms - power_loss.start_ms < delay_ms ||
        arming.arming_required() == AP_Arming::Required::NO) {
        return;
    }
    if (arming.disarm(AP_Arming::Method::AUTOLANDED)) {
        gcs().send_text(MAV_SEVERITY_NOTICE, "Landed without power, disarmed");
    }
}

#endif  // AP_VESCCAN_ENABLED
