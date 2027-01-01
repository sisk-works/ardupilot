#include "Plane.h"

#if AP_VESCCAN_ENABLED && AP_RANGEFINDER_ENABLED

/*
  A pickup needs a free bay. The driver finds out if the pack of the last
  release is gone, tries again when it is not, and keeps the line in until
  then. When no try works, the mission goes on after the pickup: at the same
  tag as after a go-around. The approach of a companion computer ends with a
  go-around, see ModeGuided::check_low_approach().
 */

bool Plane::pickup_bay_free() const
{
    const auto *vesc = AP::vesccan();
    ap_vesc_supply supply;
    return vesc == nullptr || !vesc->supply(supply) || supply.bay == AP_VESC_BAY_FREE;
}

void Plane::update_pickup_bay()
{
    const auto *vesc = AP::vesccan();
    ap_vesc_supply supply;
    const bool stuck = arming.is_armed() && vesc != nullptr && vesc->supply(supply) && supply.bay == AP_VESC_BAY_STUCK;
    const bool now_stuck = stuck && !pickup_bay_stuck;
    pickup_bay_stuck = stuck;
    if (!now_stuck || control_mode != &mode_auto || !is_flying() || g2.guided_ga_tag <= 0 ||
        mission.get_in_landing_sequence_flag()) {
        return;
    }
    const uint16_t index = mission.get_index_of_jump_tag(g2.guided_ga_tag);
    if (index > mission.get_current_nav_index() && mission.jump_to_tag(g2.guided_ga_tag)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "No pickup: mission goes on at tag %d", int(g2.guided_ga_tag));
    }
}

#endif  // AP_VESCCAN_ENABLED && AP_RANGEFINDER_ENABLED
