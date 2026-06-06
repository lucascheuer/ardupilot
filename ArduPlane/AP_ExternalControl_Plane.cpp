/*
  external control library for plane
 */


#include "AP_ExternalControl_Plane.h"
#if AP_EXTERNAL_CONTROL_ENABLED

#include "Plane.h"

/*
  Sets the target global position for a loiter point.
*/
bool AP_ExternalControl_Plane::set_global_position(const Location& loc)
{

    // set_target_location already checks if plane is ready for external control.
    // It doesn't check if flying or armed, just that it's in guided mode.
    return plane.set_target_location(loc);
}

/*
  Sets the target airspeed.
*/
bool AP_ExternalControl_Plane::set_airspeed(const float airspeed)
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // The command is only valid in guided mode.
    if (plane.control_mode != &plane.mode_guided) {
        return false;
    }

    // Assume the user wanted maximum acceleration.
    const float acc_instant = 0.0;
    return plane.mode_guided.handle_change_airspeed(airspeed, acc_instant);
#else 
  return false;
#endif
}

bool AP_ExternalControl_Plane::set_actuator_output(const float actuator[], uint8_t num_motors)
{
    if (!ready_for_external_control()) {
        return false;
    }

    if (actuator == nullptr) {
        return false;
    }

    if (num_motors > AP_MOTORS_MAX_NUM_MOTORS) {
        return false;
    }

    plane.mode_guided.set_actuator_mode(actuator, num_motors);
    return true;
}

bool AP_ExternalControl_Plane::ready_for_external_control()
{
    return plane.get_mode() == Mode::Number::GUIDED && plane.arming.is_armed();
}

#endif // AP_EXTERNAL_CONTROL_ENABLED
