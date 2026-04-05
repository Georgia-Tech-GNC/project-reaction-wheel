#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <utility>

#include "drivers/vesc_types.hpp"

namespace drivers::vesc {

template <class T>
concept Spec = requires(uint8_t* out, std::size_t cap, float amps, std::span<const uint8_t> payload) {
    { T::kFwVersionPacketId } -> std::convertible_to<uint8_t>;
    { T::kGetValuesPacketId } -> std::convertible_to<uint8_t>;

    { T::build_fw_version(out, cap) } -> std::same_as<std::size_t>;
    { T::build_get_values(out, cap) } -> std::same_as<std::size_t>;
    { T::build_set_current(amps, out, cap) } -> std::same_as<std::size_t>;

    { T::parse_fw_version(payload, std::declval<FirmwareInfo&>()) } -> std::same_as<bool>;
    { T::parse_get_values(payload, std::declval<Values&>()) } -> std::same_as<bool>;
};

struct Vesc4_12Spec {
    static constexpr uint8_t kFwVersionPacketId = 0;
    static constexpr uint8_t kGetValuesPacketId = 4;
    static constexpr uint8_t kSetCurrentPacketId = 6;

    static std::size_t build_fw_version(uint8_t* out, std::size_t cap) {
        if (cap < 1) {
            return 0;
        }

        out[0] = kFwVersionPacketId;
        return 1;
    }

    static std::size_t build_get_values(uint8_t* out, std::size_t cap) {
        if (cap < 1) {
            return 0;
        }

        out[0] = kGetValuesPacketId;
        return 1;
    }

    static std::size_t build_set_current(float amps, uint8_t* out, std::size_t cap) {
        if (cap < 5) {
            return 0;
        }

        std::size_t ind = 0;
        out[ind++] = kSetCurrentPacketId;
        append_int32(out, static_cast<int32_t>(amps * 1000.0f), ind);
        return ind;
    }

    static bool parse_fw_version(std::span<const uint8_t> payload, FirmwareInfo& out) {
        if (payload.size() < 3 || payload[0] != kFwVersionPacketId) {
            return false;
        }

        std::size_t ind = 1;
        out = FirmwareInfo{};
        out.major = payload[ind++];
        out.minor = payload[ind++];

        std::size_t hw_len = 0;
        while (ind + hw_len < payload.size() && payload[ind + hw_len] != 0) {
            ++hw_len;
        }

        if (ind + hw_len >= payload.size()) {
            return false;
        }

        const std::size_t copy_len = hw_len < (out.hardware_name.size() - 1) ? hw_len : (out.hardware_name.size() - 1);
        if (copy_len > 0) {
            std::memcpy(out.hardware_name.data(), payload.data() + ind, copy_len);
        }
        out.hardware_name[copy_len] = '\0';
        ind += hw_len + 1;

        if ((payload.size() - ind) < out.uuid.size()) {
            return false;
        }

        std::memcpy(out.uuid.data(), payload.data() + ind, out.uuid.size());
        return true;
    }

    static bool parse_get_values(std::span<const uint8_t> payload, Values& out) {
        if (payload.size() < 1 || payload[0] != kGetValuesPacketId) {
            return false;
        }

        std::size_t ind = 1;
        Values parsed{};

        if (!read_float16(payload, ind, 10.0f, parsed.mosfet_temp_C)) return false;
        if (!read_float16(payload, ind, 10.0f, parsed.motor_temp_C)) return false;
        if (!read_float32(payload, ind, 100.0f, parsed.motor_current_A)) return false;
        if (!read_float32(payload, ind, 100.0f, parsed.input_current_A)) return false;
        if (!read_float32(payload, ind, 100.0f, parsed.id_current_A)) return false;
        if (!read_float32(payload, ind, 100.0f, parsed.iq_current_A)) return false;
        if (!read_float16(payload, ind, 1000.0f, parsed.duty_cycle)) return false;
        if (!read_float32(payload, ind, 1.0f, parsed.rpm)) return false;
        if (!read_float16(payload, ind, 10.0f, parsed.input_voltage_V)) return false;
        if (!read_float32(payload, ind, 10000.0f, parsed.amp_hours)) return false;
        if (!read_float32(payload, ind, 10000.0f, parsed.amp_hours_charged)) return false;
        if (!read_float32(payload, ind, 10000.0f, parsed.watt_hours)) return false;
        if (!read_float32(payload, ind, 10000.0f, parsed.watt_hours_charged)) return false;
        if (!read_int32(payload, ind, parsed.tachometer)) return false;
        if (!read_int32(payload, ind, parsed.tachometer_abs)) return false;

        if (ind >= payload.size()) {
            return false;
        }
        parsed.fault_code = payload[ind++];

        if (ind + 4 <= payload.size()) {
            float pid_pos = 0.0f;
            if (!read_float32(payload, ind, 1000000.0f, pid_pos)) {
                return false;
            }
            parsed.position_pid = pid_pos;
        }

        out = parsed;
        return true;
    }

private:
    static void append_int32(uint8_t* out, int32_t value, std::size_t& ind) {
        out[ind++] = static_cast<uint8_t>((value >> 24) & 0xFF);
        out[ind++] = static_cast<uint8_t>((value >> 16) & 0xFF);
        out[ind++] = static_cast<uint8_t>((value >> 8) & 0xFF);
        out[ind++] = static_cast<uint8_t>(value & 0xFF);
    }

    static bool read_int16(std::span<const uint8_t> payload, std::size_t& ind, int16_t& out) {
        if (ind + 2 > payload.size()) {
            return false;
        }

        out = static_cast<int16_t>(
            (static_cast<uint16_t>(payload[ind]) << 8) |
            static_cast<uint16_t>(payload[ind + 1]));
        ind += 2;
        return true;
    }

    static bool read_int32(std::span<const uint8_t> payload, std::size_t& ind, int32_t& out) {
        if (ind + 4 > payload.size()) {
            return false;
        }

        out =
            (static_cast<int32_t>(payload[ind]) << 24) |
            (static_cast<int32_t>(payload[ind + 1]) << 16) |
            (static_cast<int32_t>(payload[ind + 2]) << 8) |
            static_cast<int32_t>(payload[ind + 3]);
        ind += 4;
        return true;
    }

    static bool read_float16(std::span<const uint8_t> payload, std::size_t& ind, float scale, float& out) {
        int16_t raw = 0;
        if (!read_int16(payload, ind, raw)) {
            return false;
        }

        out = static_cast<float>(raw) / scale;
        return true;
    }

    static bool read_float32(std::span<const uint8_t> payload, std::size_t& ind, float scale, float& out) {
        int32_t raw = 0;
        if (!read_int32(payload, ind, raw)) {
            return false;
        }

        out = static_cast<float>(raw) / scale;
        return true;
    }
};

} // namespace drivers::vesc
