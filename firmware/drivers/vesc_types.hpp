#pragma once

#include <array>
#include <cstdint>

namespace drivers {

struct FirmwareInfo {
    uint8_t major{0};
    uint8_t minor{0};
    std::array<char, 32> hardware_name{};
    std::array<uint8_t, 12> uuid{};
};

struct Values {
    float mosfet_temp_C{0.0f};
    float motor_temp_C{0.0f};
    float motor_current_A{0.0f};
    float input_current_A{0.0f};
    float id_current_A{0.0f};
    float iq_current_A{0.0f};
    float duty_cycle{0.0f};
    float rpm{0.0f};
    float input_voltage_V{0.0f};
    float amp_hours{0.0f};
    float amp_hours_charged{0.0f};
    float watt_hours{0.0f};
    float watt_hours_charged{0.0f};
    int32_t tachometer{0};
    int32_t tachometer_abs{0};
    uint8_t fault_code{0};
    float position_pid{0.0f};
};

struct Config {
    float max_current_A{0.0f};
    float max_slew_A_per_s{0.0f};
    uint32_t command_timeout_ms{0};
    bool send_zero_when_disarmed{true};
};

} // namespace drivers
