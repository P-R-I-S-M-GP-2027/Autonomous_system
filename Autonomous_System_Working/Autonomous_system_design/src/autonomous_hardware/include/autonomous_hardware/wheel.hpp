#pragma once

#include <cstdint>
#include <string>

namespace autonomous_hardware
{

class Wheel
{
public:

    Wheel() = default;

    // Initialize the wheel using its name and encoder resolution.
    void setup(const std::string & wheel_name, int ticks_per_rev);

    // Return the wheel's angular position in radians.
    double angle() const;

    // Wheel identification
    std::string name_;

    // Total accumulated encoder ticks
    int64_t enc_ = 0;

    // Commanded wheel velocity (rad/s)
    double cmd_ = 0.0;

    // Measured wheel position (rad)
    double pos_ = 0.0;

    // Measured wheel velocity (rad/s)
    double vel_ = 0.0;

    // Wheel effort
    double eff_ = 0.0;

    // Velocity setpoint
    double vel_set_pt_ = 0.0;

    // Angular displacement represented by one encoder tick (rad/tick)
    double rads_per_tick_ = 0.0;
};

}  // namespace autonomous_hardware
