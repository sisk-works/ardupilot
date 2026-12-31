#include "Plane.h"

#if AP_VESCCAN_ENABLED

/*
  Full throttle for a short time, before the load of a pickup comes: a hook
  that catches a pack slows the aircraft before TECS can react. The command
  MAV_CMD_USER_2 starts it, as a mission item or from a companion computer.
  It ends by itself, because the motors and the packs permit it only for some
  seconds.
 */

// the pause before the next one, as a multiple of the last one. EST, for the temperature of the packs
static constexpr uint8_t PAUSE = 4;

// 0 seconds is the usual time
bool Plane::open_throttle(float seconds)
{
    if (!is_positive(g2.throttle_open_max) || isnan(seconds) || seconds < 0 ||
        !control_mode->does_auto_throttle() || !is_flying() || landing.is_flaring() ||
        power_loss.motors_locked || g2.motor_stop.active()) {
        return false;
    }
    if (throttle_is_open()) {
        // more requests do not make it longer
        return true;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (throttle_open.time_ms != 0 && now_ms - throttle_open.start_ms < (1U + PAUSE) * throttle_open.time_ms) {
        return false;
    }
    const float time_s = MIN(is_positive(seconds) ? seconds : 2.5f, g2.throttle_open_max.get());
    throttle_open.start_ms = now_ms;
    throttle_open.time_ms = MAX(time_s, 0.1f) * 1000;
    gcs().send_text(MAV_SEVERITY_INFO, "Throttle open for %.1f s", double(time_s));
    return true;
}

bool Plane::throttle_is_open() const
{
    return throttle_open.time_ms != 0 && AP_HAL::millis() - throttle_open.start_ms < throttle_open.time_ms &&
           arming.is_armed() && control_mode->does_auto_throttle() && !landing.is_flaring() &&
           !power_loss.motors_locked && !g2.motor_stop.active();
}

#endif  // AP_VESCCAN_ENABLED
