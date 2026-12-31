/*
  mode AutoLand without thrust: the bus of the motors has no power, see
  power_loss.cpp. TECS holds the airspeed with the pitch. Here is the path.

  1) A landing of the mission is reachable when the height is enough for the way
     to it, one turn to its direction and the final. The aircraft flies to a
     circle that touches the final. More height makes the final longer, much
     more height makes full circles.
  2) No landing is reachable: the aircraft flies towards the nearest one. When
     the height is just enough for it, it turns into the wind and lands there.

  Both ways end with NAV_LAND, which has the flare with the rangefinder.
 */
#include "mode.h"
#include "Plane.h"

#if MODE_AUTOLAND_ENABLED && AP_VESCCAN_ENABLED

// bank angle of the turns
static constexpr float BANK_DEG = 30;
// the largest bank angle on the circle, with a tail wind
static constexpr float MOST_BANK_DEG = 40;
// the sink rate in this turn, divided by the one in a straight glide. The lift is 1.15 times the weight
static constexpr float TURN_SINK = 1.25;
// m/s, less wind does not change the direction of the landing
static constexpr float CALM = 2;
// m, no turn below this height
static constexpr float LEVEL_HEIGHT = 10;
// steps in the search for the length of the final
static constexpr uint8_t STEPS = 24;

bool ModeAutoLand::glide_wanted() const
{
    return is_positive(glide_ratio) && plane.power_loss.dead;
}

// true airspeed of the glide
float ModeAutoLand::Glide::speed() const
{
    return MAX(plane.aparm.airspeed_cruise.get(), 1) * plane.ahrs.get_EAS2TAS();
}

// the radius for BANK_DEG. With much wind the bank angle at the largest ground speed counts
float ModeAutoLand::Glide::turn_radius() const
{
    const float airspeed = speed();
    return MAX(MAX(sq(airspeed) / tanf(radians(BANK_DEG)), sq(airspeed + wind().length()) / tanf(radians(MOST_BANK_DEG))) / GRAVITY_MSS, 1);
}

Vector2f ModeAutoLand::Glide::wind() const
{
    Vector3f estimate;
    // the last estimate is better than none
    IGNORE_RETURN(plane.ahrs.get_wind(estimate));
    return estimate.xy();
}

// m of ground for each m of height on this course
float ModeAutoLand::Glide::range_for_height(float course_deg) const
{
    const Vector2f w = wind();
    const Vector2f course { cosf(radians(course_deg)), sinf(radians(course_deg)) };
    const float airspeed = speed();
    const float ground = w * course + safe_sqrt(sq(airspeed) - sq(w % course));
    return ratio * MAX(ground / airspeed, 0.05f);
}

float ModeAutoLand::Glide::turn_height(float angle_deg) const
{
    // the slow half of a circle in the wind takes more time than the fast half saves
    const float wind_part = MIN(sq(wind().length() / speed()), 0.5f);
    return turn_radius() * radians(angle_deg) * TURN_SINK / (ratio * (1 - wind_part));
}

// into the wind, or straight on without wind
float ModeAutoLand::Glide::best_direction() const
{
    const Vector2f w = wind();
    if (w.length() < CALM) {
        return plane.ahrs.get_yaw_deg();
    }
    return wrap_360(degrees(atan2f(-w.y, -w.x)));
}

// height above the landing point. The rangefinder has the ground below the aircraft
float ModeAutoLand::Glide::height() const
{
    ftype h = 0;
    IGNORE_RETURN(plane.current_loc.get_height_above(land, h));
#if AP_RANGEFINDER_ENABLED
    if (plane.rangefinder_state.in_range && plane.rangefinder_state.in_range_count > 5) {
        h = MIN(h, plane.rangefinder_state.height_estimate);
    }
#endif
    return h;
}

/*
  the way from here to the landing point: straight to the circle, on the circle
  to its contact with the final, and the final
 */
ModeAutoLand::Glide::Path ModeAutoLand::Glide::path(float final_length, int8_t clockwise) const
{
    Path p {};
    const float radius = turn_radius();
    p.start = land;
    p.start.offset_bearing(direction, -final_length);
    p.centre = p.start;
    p.centre.offset_bearing(direction + clockwise * 90, radius);

    const Vector2f from_centre = p.centre.get_distance_NE(plane.current_loc);
    const float distance = from_centre.length();
    float angle = degrees(atan2f(from_centre.y, from_centre.x));
    float turn = 0;
    if (distance > radius) {
        angle += clockwise * degrees(acosf(radius / distance));
        p.straight = safe_sqrt(sq(distance) - sq(radius));
        turn = fabsf(wrap_180(angle + clockwise * 90 - plane.ahrs.get_yaw_deg()));
    }
    p.contact = p.centre;
    p.contact.offset_bearing(angle, radius);
    p.arc = wrap_360(clockwise * (direction - clockwise * 90 - angle));
    const float yaw_left = wrap_360(clockwise * (direction - plane.ahrs.get_yaw_deg()));
    if (p.arc > 350 || (p.arc > 270 && (yaw_left < 90 || yaw_left > 330) && distance < 1.5f * radius)) {
        // the end of the turn, and not the start of one more circle
        p.arc = 0;
    }
    p.need = p.straight / range_for_height(angle + clockwise * 90) + turn_height(turn + p.arc) + final_length / range_for_height(direction);
    return p;
}

// the side with the shorter way
void ModeAutoLand::Glide::select_side()
{
    const float shortest = plane.mode_autoland.glide_final;
    side = path(shortest, 1).need <= path(shortest, -1).need ? 1 : -1;
}

/*
  select the landing that needs the least height. Home is the landing point when the mission has none
 */
void ModeAutoLand::Glide::select_landing()
{
    const auto &mission = plane.mission;
    Location previous;
    bool have_previous = false, found = false;
    float least = 0;
    for (uint16_t i=1; i<mission.num_commands(); i++) {
        AP_Mission::Mission_Command cmd;
        if (!mission.read_cmd_from_storage(i, cmd) || !AP_Mission::is_nav_cmd(cmd) ||
            !AP_Mission::stored_in_location(cmd.id) || (cmd.content.location.lat == 0 && cmd.content.location.lng == 0)) {
            continue;
        }
        if (cmd.id == MAV_CMD_NAV_LAND) {
            Glide other {};
            other.ratio = ratio;
            other.land = cmd.content.location;
            other.direction = have_previous && previous.get_distance(other.land) > 10 ?
                              degrees(previous.get_bearing(other.land)) : best_direction();
            other.select_side();
            const float need = other.path(plane.mode_autoland.glide_final, other.side).need;
            if (!found || need < least) {
                least = need;
                land = other.land;
                direction = other.direction;
                side = other.side;
                found = true;
            }
        }
        previous = cmd.content.location;
        have_previous = true;
    }
    if (!found) {
        land = plane.ahrs.get_home();
        direction = best_direction();
        select_side();
    }
}

void ModeAutoLand::glide_enter()
{
    glide = {};
    glide.ratio = glide_ratio;
    glide.select_landing();
    glide.length = glide_final;
    plane.auto_state.next_wp_crosstrack = false;
    plane.set_target_altitude_current();
    plane.set_flight_stage(AP_FixedWing::FlightStage::NORMAL);
    plane.set_next_WP(glide.land);

    const float need = glide.path(glide_final, glide.side).need * glide_factor();
    const float height = glide.height();
    const bool reachable = need <= height;
    glide.stage = reachable ? GlideStage::CIRCLE : GlideStage::SEARCH;
    gcs().send_text(MAV_SEVERITY_CRITICAL, reachable ? "Glide to the landing: needs %.0f of %.0f m" :
                    "Landing not reachable: needs %.0f, has %.0f m", double(need), double(height));
}

void ModeAutoLand::glide_navigate()
{
    if (!plane.power_loss.motors_locked && !plane.power_loss.dead) {
        glide_power_is_back();
        return;
    }
    switch (glide.stage) {
    case GlideStage::NONE:
        break;
    case GlideStage::CIRCLE:
        glide_circle();
        break;
    case GlideStage::SEARCH:
        glide_search();
        break;
    case GlideStage::TURN:
        glide_turn();
        break;
    case GlideStage::FINAL:
        glide_keep_point_ahead();
        break;
    }
}

void ModeAutoLand::glide_power_is_back()
{
    const bool lands = glide.stage == GlideStage::FINAL && !glide.outside;
    glide.stage = GlideStage::NONE;
    if (lands) {
        // NAV_LAND goes on with thrust
        return;
    }
    IGNORE_RETURN(plane.set_mode(plane.mode_rtl, ModeReason::BATTERY_FAILSAFE));
}

// the longest final for this height, not longer than the value
float ModeAutoLand::glide_longest_final(float longest, int8_t side) const
{
    const float height = glide.height();
    longest = MIN(longest, glide_final + glide_room());
    for (uint8_t i=0; i<STEPS; i++) {
        const float length = linear_interpolate(longest, glide_final, i, 0, STEPS);
        if (glide.path(length, side).need * glide_factor() <= height) {
            return length;
        }
    }
    return glide_final;
}

// a final that is longer by this value needs the height of a full circle: the way out, and the way back
float ModeAutoLand::glide_room() const
{
    return float(M_PI) * glide.turn_radius() * TURN_SINK;
}

// the height is enough for one full circle before the shortest final
bool ModeAutoLand::glide_has_circle(int8_t side) const
{
    return (glide.path(glide_final, side).need + glide.turn_height(360)) * glide_path_factor() <= glide.height();
}

// the side and the length of the final that leave the least height, far from the landing
void ModeAutoLand::glide_select_path()
{
    const float height = glide.height();
    const int8_t now = glide.side;
    float least = -1;
    for (const int8_t side : { now, int8_t(-now) }) {
        const float length = glide_has_circle(side) ? glide_final : glide_longest_final(glide_final + glide_room(), side);
        const auto path = glide.path(length, side);
        float left = height - path.need * glide_path_factor();
        if (left < 0) {
            continue;
        }
        // the margin of a long final makes the landing long
        left = fmodf(left, glide.turn_height(360) * glide_path_factor()) +
               (length - glide_final) / glide.range_for_height(glide.direction) * (glide_path_factor() - 1);
        if (path.arc < 90) {
            // a longer turn can use more height, when the aircraft glides better than the calculation
            left += 5;
        }
        if (is_negative(least) || left < least - 5) {
            least = left;
            glide.side = side;
            glide.length = length;
        }
    }
}

// to the circle, and on the circle to the final
void ModeAutoLand::glide_circle()
{
    const float height = glide.height();
    const float radius = glide.turn_radius();
    const bool one_more_circle = glide_has_circle(glide.side);

    auto here = glide.path(glide.length, glide.side);
    if (one_more_circle) {
        glide.length = glide_final;
    }
    if (here.straight > 6 * radius) {
        glide_select_path();
    } else if (one_more_circle) {
        // full circles before the shortest final
    } else if (here.straight > radius) {
        glide.length = glide_longest_final(glide.length + 0.5f * glide_room(), glide.side);
    } else if (here.arc < 230) {
        // the aircraft flies away from the landing, a longer final continues its path. The end of the turn does not
        glide.length = glide_longest_final(glide.length + (here.arc > 60 ? glide_room() : 0), glide.side);
    }
    here = glide.path(glide.length, glide.side);

    // position on the final: metres before the landing point, and metres beside the line
    const Vector2f course { cosf(radians(glide.direction)), sinf(radians(glide.direction)) };
    const Vector2f to_land = plane.current_loc.get_distance_NE(glide.land);
    const bool on_final = fabsf(wrap_180(glide.direction - plane.ahrs.get_yaw_deg())) < 25 &&
                          to_land * course > 0.6f * glide_final && fabsf(to_land % course) < 0.6f * radius;
    if (on_final && !one_more_circle) {
        glide_land(here.start, glide.land);
        return;
    }
    if (height < LEVEL_HEIGHT) {
        // more sink than in the calculation
        glide_land_ahead();
        return;
    }
    if (here.need > height) {
        // first the shortest way
        glide.length = glide_final;
        glide.select_side();
        here = glide.path(glide.length, glide.side);
    }
    if (here.need > height) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Landing not reachable: needs %.0f, has %.0f m", double(here.need), double(height));
        glide.stage = GlideStage::SEARCH;
        return;
    }
    if (here.straight > radius) {
        plane.nav_controller->update_waypoint(plane.current_loc, here.contact);
    } else {
        plane.nav_controller->update_loiter(here.centre, radius, glide.side);
    }
}

// towards the landing, and around it, until the height is just enough for a landing into the wind
void ModeAutoLand::glide_search()
{
    const float height = glide.height();
    glide.select_side();
    if (glide.path(glide_final, glide.side).need * glide_factor() <= height) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Landing is reachable");
        glide.length = glide_final;
        glide.stage = GlideStage::CIRCLE;
        return;
    }
    const float wanted = glide.best_direction();
    const float turn = wrap_180(wanted - plane.ahrs.get_yaw_deg());
    const float need = glide.turn_height(fabsf(turn)) + glide_final / glide.range_for_height(wanted);
    if (need * glide_factor() < height) {
        plane.nav_controller->update_loiter(glide.land, glide.turn_radius(), glide.side);
        return;
    }
    // with little height only a part of the turn
    const float most = MAX(height - 2 * LEVEL_HEIGHT, 0) / glide.turn_height(1);
    glide.direction = wrap_360(plane.ahrs.get_yaw_deg() + constrain_float(turn, -most, most));
    glide.stage = GlideStage::TURN;
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Landing here, heading %.0f", double(glide.direction));
}

void ModeAutoLand::glide_turn()
{
    const float error = wrap_180(glide.direction - plane.ahrs.get_yaw_deg());
    if (fabsf(error) > 10 && glide.height() > LEVEL_HEIGHT) {
        plane.nav_controller->update_heading_hold(wrap_360(glide.direction) * 100);
        return;
    }
    glide_land_ahead();
}

// wings level on the course of now
void ModeAutoLand::glide_land_ahead()
{
    glide.outside = true;
    glide.direction = plane.gps.ground_speed() > 5 ? plane.gps.ground_course() : plane.ahrs.get_yaw_deg();
    Location point = plane.current_loc;
    point.offset_bearing(glide.direction, MAX(glide.height() * glide.range_for_height(glide.direction), 50));
    point.copy_alt_from(glide.land);
    glide_land(plane.current_loc, point);
}

void ModeAutoLand::glide_land(const Location &from, const Location &to)
{
    land_start = from;
    land_start.copy_alt_from(plane.current_loc);
    cmd_land = {};
    cmd_land.id = MAV_CMD_NAV_LAND;
    cmd_land.content.location = to;
    glide.stage = GlideStage::FINAL;
    stage = AutoLandStage::LANDING;
    plane.start_command(cmd_land);
    plane.prev_WP_loc = land_start;
}

/*
  NAV_LAND starts the flare at the landing point when the rangefinder has no
  value. So the point must not come before the ground
 */
void ModeAutoLand::glide_keep_point_ahead()
{
    if (plane.landing.is_flaring()) {
        return;
    }
    glide.land = plane.next_WP_loc;
    const float height = glide.height();
    if (height < LEVEL_HEIGHT) {
        return;
    }
    const float direction = degrees(plane.prev_WP_loc.get_bearing(plane.next_WP_loc));
    const Vector2f course { cosf(radians(direction)), sinf(radians(direction)) };
    const float left = plane.current_loc.get_distance_NE(plane.next_WP_loc) * course;
    const float reach = height * glide.range_for_height(direction);
    if (left < reach) {
        plane.next_WP_loc.offset_bearing(direction, reach - left);
    }
}

#endif  // MODE_AUTOLAND_ENABLED && AP_VESCCAN_ENABLED
