#include "Copter.h"
#include <AP_Mount/AP_Mount.h>

#if MODE_TRIANGLE_ENABLED

/*
 * Triangle flight mode
 *
 * Flies through three points:
 * A -> B -> C -> A
 */

const AP_Param::GroupInfo ModeTriangle::var_info[] = {
    // @Param: SIDE_M
    // @DisplayName: Triangle side length
    // @Description: Side length of the triangular waypoint path
    // @Units: m
    // @Range: 1 100
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("SIDE_M", 1, ModeTriangle, _side_length_m, 10.0f),

    AP_GROUPEND
};

ModeTriangle::ModeTriangle(void) : Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool ModeTriangle::init(bool)
{
    if (!copter.position_ok()) {
        return false;
    }

    // Initialize waypoint navigation from the vehicle's current stopping point.
    wp_nav->wp_and_spline_init_m();

    const float side_length_m = _side_length_m.get();
    triangle_points[0] = pos_control->get_pos_estimate_NED_m();
    triangle_points[1] = triangle_points[0];
    triangle_points[1].x += side_length_m;
    triangle_points[2] = triangle_points[0];
    triangle_points[2].x += side_length_m * 0.5f;
    triangle_points[2].y += side_length_m * 0.8660254f;

    current_point = 1;
    stage = TriangleState::STORING_POINTS;
    points_initialized = true;
    is_auto = false;
    is_suspended = false;
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

    if (!wp_nav->set_wp_destination_NED_m(triangle_points[current_point])) {
        return false;
    }

    return true;
}

void ModeTriangle::exit()
{
    is_auto = false;
    is_suspended = false;
    stage = TriangleState::STORING_POINTS;
}

void ModeTriangle::init_auto()
{
    stage = TriangleState::AUTO;
    is_auto = true;
    is_suspended = false;
}

void ModeTriangle::run_auto()
{
    if (is_auto && !is_suspended) {
        run();
    }
}

void ModeTriangle::suspend_auto()
{
    is_suspended = true;
    stage = TriangleState::MANUAL_REGAIN;
}

void ModeTriangle::save_triangle_point(uint8_t point_index)
{
    if (point_index >= ARRAY_SIZE(triangle_points)) {
        return;
    }

    triangle_points[point_index] = pos_control->get_pos_estimate_NED_m();
    points_initialized = true;
}

bool ModeTriangle::reached_destination()
{
    return wp_nav->reached_wp_destination();
}

void ModeTriangle::return_to_manual_control(bool maintain_target)
{
    is_auto = false;
    is_suspended = false;
    stage = TriangleState::MANUAL_REGAIN;

    if (maintain_target) {
        loiter_nav->init_target();
    }
}

float ModeTriangle::wp_distance_m() const
{
    return wp_nav->get_wp_distance_to_destination_m();
}

float ModeTriangle::wp_bearing_deg() const
{
    return degrees(wp_nav->get_wp_bearing_to_destination_rad());
}

float ModeTriangle::crosstrack_error_m() const
{
    return wp_nav->crosstrack_error_m();
}

void ModeTriangle::run()
{
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    motors->set_desired_spool_state(
        AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED
    );

    copter.failsafe_terrain_set_status(wp_nav->update_wpnav());

    if (wp_nav->reached_wp_destination()) {
        const uint8_t next_point = (uint8_t)((current_point + 1U) % ARRAY_SIZE(triangle_points));
        if (wp_nav->set_wp_destination_NED_m(triangle_points[next_point])) {
            current_point = next_point;
        } else {
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        }
    }

    pos_control->D_update_controller();

    attitude_control->input_thrust_vector_heading(
        pos_control->get_thrust_vector(),
        auto_yaw.get_heading()
    );
}

#endif
