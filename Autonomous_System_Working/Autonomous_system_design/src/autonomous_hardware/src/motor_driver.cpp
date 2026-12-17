#include "autonomous_hardware/motor_driver.hpp"

#include <chrono>
#include <cctype>
#include <iostream>
#include <sstream>
#include <thread>
#include <exception>

namespace autonomous_hardware
{

namespace
{

std::string trim_whitespace(std::string value)
{
    while (!value.empty() &&
           std::isspace(static_cast<unsigned char>(value.back())))
    {
        value.pop_back();
    }

    std::size_t first = 0;

    while (first < value.size() &&
           std::isspace(static_cast<unsigned char>(value[first])))
    {
        ++first;
    }

    return value.substr(first);
}

}  // namespace


bool MotorDriver::setup(
    const std::string & serial_device,
    int32_t baud_rate,
    int32_t timeout_ms)
{
    timeout_ms_ = timeout_ms;

    if (timeout_ms <= 0)
    {
        std::cerr << "Invalid serial timeout." << std::endl;
        return false;
    }

    try
    {
        serial_port_.Open(serial_device);

        // This protocol currently supports firmware configured for 57600 baud.
        if (baud_rate != 57600)
        {
            std::cerr << "Only firmware baud rate 57600 is supported."
                      << std::endl;

            serial_port_.Close();
            return false;
        }

        serial_port_.SetBaudRate(LibSerial::BaudRate::BAUD_57600);
        serial_port_.SetCharacterSize(
            LibSerial::CharacterSize::CHAR_SIZE_8);
        serial_port_.SetParity(LibSerial::Parity::PARITY_NONE);
        serial_port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
        serial_port_.SetFlowControl(
            LibSerial::FlowControl::FLOW_CONTROL_NONE);

        serial_port_.SetDTR(false);
        serial_port_.SetRTS(false);

        serial_port_.FlushIOBuffers();

        // Allow the ESP32 firmware to finish booting.
        std::this_thread::sleep_for(std::chrono::seconds(2));

        serial_port_.FlushIOBuffers();

        // Verify that the expected firmware is responding.
        const std::string response =
            trim_whitespace(send_msg("b"));

        if (response != std::to_string(baud_rate))
        {
            std::cerr
                << "ESP32 startup handshake failed. Expected "
                << baud_rate
                << ", received: "
                << response
                << std::endl;

            serial_port_.Close();
            return false;
        }
    }
    catch (const std::exception & e)
    {
        std::cerr << "Serial setup failed: "
                  << e.what() << std::endl;

        if (serial_port_.IsOpen())
        {
            serial_port_.Close();
        }

        return false;
    }

    return serial_port_.IsOpen();
}


bool MotorDriver::is_connected() const
{
    return serial_port_.IsOpen();
}


void MotorDriver::send_empty_msg()
{
    send_msg("");
}


bool MotorDriver::read_encoder_values(Encoders & encoders)
{
    const std::string response = send_msg("e");

    if (response.empty())
    {
        return false;
    }

    std::istringstream stream(response);

    int32_t left_encoder = 0;
    int32_t right_encoder = 0;

    if (!(stream >> left_encoder >> right_encoder))
    {
        std::cerr << "Invalid encoder response: "
                  << response << std::endl;

        return false;
    }

    // Reject unexpected additional data.
    std::string extra;

    if (stream >> extra)
    {
        std::cerr << "Unexpected data in encoder response: "
                  << response << std::endl;

        return false;
    }

    encoders[0] = left_encoder;
    encoders[1] = right_encoder;

    return true;
}


void MotorDriver::write_msg(const std::string & message)
{
    if (!serial_port_.IsOpen())
    {
        return;
    }

    const std::string message_to_send = message + '\r';

    serial_port_.Write(message_to_send);
}


bool MotorDriver::set_motor_values(
    int left_value,
    int right_value)
{
    std::stringstream stream;

    stream << "m " << left_value << " " << right_value;

    // The ESP32 firmware should respond with "OK".
    return trim_whitespace(send_msg(stream.str())) == "OK";
}


void MotorDriver::set_pid_values(
    float kp,
    float kd,
    float ki,
    float ko)
{
    std::stringstream stream;

    stream << "u "
           << kp << ":"
           << kd << ":"
           << ki << ":"
           << ko;

    send_msg(stream.str());
}


std::string MotorDriver::send_msg(const std::string & message)
{
    if (!serial_port_.IsOpen())
    {
        std::cerr << "Cannot send message: serial port is closed."
                  << std::endl;

        return "";
    }

    try
    {
        // Protocol: commands terminate with carriage return.
        const std::string message_to_send = message + '\r';

        serial_port_.Write(message_to_send);

        // Responses terminate with newline.
        std::string response;

        serial_port_.ReadLine(
            response,
            '\n',
            timeout_ms_);

        return response;
    }
    catch (const LibSerial::ReadTimeout &)
    {
        std::cerr << "Response timeout for command: "
                  << message << std::endl;

        return "";
    }
    catch (const std::exception & e)
    {
        std::cerr << "Serial communication error: "
                  << e.what() << std::endl;

        return "";
    }
}


void MotorDriver::close()
{
    if (serial_port_.IsOpen())
    {
        try
        {
            serial_port_.Close();
        }
        catch (const std::exception & e)
        {
            std::cerr << "Error closing serial port: "
                      << e.what() << std::endl;
        }
    }
}

}  // namespace autonomous_hardware
