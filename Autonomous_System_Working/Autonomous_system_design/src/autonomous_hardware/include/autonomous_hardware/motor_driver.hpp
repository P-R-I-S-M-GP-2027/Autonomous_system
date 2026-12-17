#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <libserial/SerialPort.h>

namespace autonomous_hardware
{

class MotorDriver
{
public:

    // Encoder readings:
    // [0] = left wheel
    // [1] = right wheel
    using Encoders = std::array<int32_t, 2>;

    MotorDriver() = default;

    // Establish the serial connection with the ESP32.
    bool setup(
        const std::string & serial_device,
        int32_t baud_rate,
        int32_t timeout_ms);

    // Send an empty message to synchronize with the ESP32.
    void send_empty_msg();

    // Receive left and right encoder counts from the ESP32.
    bool read_encoder_values(Encoders & encoders);

    // Send target values to the left and right motors.
    bool set_motor_values(int left_value, int right_value);

    // Configure the motor controller PID gains.
    void set_pid_values(
        float kp,
        float kd,
        float ki,
        float ko);

    // Check whether the serial connection is open.
    bool is_connected() const;

    // Send a message and wait for its response.
    std::string send_msg(const std::string & message);

    // Send a message without waiting for a response.
    void write_msg(const std::string & message);

    // Close the serial connection safely.
    void close();

private:

    LibSerial::SerialPort serial_port_;

    int32_t timeout_ms_{25};
};

}  // namespace autonomous_hardware
