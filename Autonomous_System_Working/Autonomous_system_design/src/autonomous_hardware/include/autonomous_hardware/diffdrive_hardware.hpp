#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "autonomous_hardware/motor_driver.hpp"
#include "autonomous_hardware/wheel.hpp"

namespace autonomous_hardware
{

class DiffDriveHardware : public hardware_interface::SystemInterface
{
public:

    DiffDriveHardware() = default;

    // Initialize the hardware component and read its configuration.
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareComponentInterfaceParams & params)
        override;

    // Configure the ESP32 communication layer.
    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state)
        override;

    // Export wheel position and velocity feedback.
    std::vector<hardware_interface::StateInterface>
    export_state_interfaces() override;

    // Export wheel velocity command interfaces.
    std::vector<hardware_interface::CommandInterface>
    export_command_interfaces() override;

    // Prepare hardware for operation.
    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state)
        override;

    // Stop the motors and deactivate hardware.
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state)
        override;

    // Read encoder feedback from the ESP32.
    hardware_interface::return_type read(
        const rclcpp::Time & time,
        const rclcpp::Duration & period) override;

    // Send wheel velocity commands to the ESP32.
    hardware_interface::return_type write(
        const rclcpp::Time & time,
        const rclcpp::Duration & period) override;

private:

    // Hardware configuration parameter names.
    const std::string kLeftWheelNameParam{"left_wheel_name"};
    const std::string kRightWheelNameParam{"right_wheel_name"};
    const std::string kSerialDeviceParam{"serial_device"};
    const std::string kBaudRateParam{"baud_rate"};
    const std::string kTimeoutParam{"timeout_ms"};
    const std::string kEncTicksPerRevParam{"enc_ticks_per_rev"};
    const std::string kPidRateHzParam{"pid_rate_hz"};
    const std::string kMaxTicksPerFrameParam{"max_ticks_per_frame"};
    const std::string kLeftEncoderSignParam{"left_encoder_sign"};
    const std::string kRightEncoderSignParam{"right_encoder_sign"};

    struct Config
    {
        std::string left_wheel_name{"left_wheel_joint"};
        std::string right_wheel_name{"right_wheel_joint"};

        int enc_ticks_per_rev{1498};

        double pid_rate_hz{50.0};

        int max_ticks_per_frame{100};

        int left_encoder_sign{1};
        int right_encoder_sign{1};

        std::string serial_device{"/dev/ttyUSB0"};
        int baud_rate{57600};
        int timeout_ms{25};
    };

    Config config_;

    // Communication with the ESP32.
    MotorDriver motor_driver_;

    // Wheel representations.
    Wheel left_wheel_;
    Wheel right_wheel_;

    // Previous raw encoder readings.
    int32_t previous_left_encoder_raw_{0};
    int32_t previous_right_encoder_raw_{0};

    // Encoder initialization and timing.
    bool encoder_initialized_{false};
    double encoder_elapsed_s_{0.0};

    // Communication error tracking.
    int consecutive_read_failures_{0};

    static constexpr int kMaxConsecutiveReadFailures{10};

    rclcpp::Logger logger_{
        rclcpp::get_logger("DiffDriveHardware")};
};

}  // namespace autonomous_hardware
