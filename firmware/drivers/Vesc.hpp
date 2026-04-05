#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "drivers/vesc_spec.hpp"
#include "drivers/vesc_transport_concepts.hpp"
#include "drivers/vesc_types.hpp"

namespace drivers {

template <vesc::Transport Transport, vesc::Spec Spec>
class Vesc {
public:
    explicit Vesc(Transport& transport, Config cfg = {});

    bool service_rx();

    bool request_firmware();
    bool request_values();

    void set_current_command(float amps, uint32_t now_ms);
    bool send_current(uint32_t now_ms);

    void arm();
    void disarm();
    bool is_armed() const;

    bool read_firmware(FirmwareInfo& out);
    bool read_values(Values& out);

private:
    static constexpr std::size_t kPayloadBufferSize = 256;

    Transport& transport_;
    Config cfg_;

    bool armed_{false};

    FirmwareInfo fw_{};
    bool fw_updated_{false};
    Values vals_{};
    bool vals_updated_{false};

    float cmd_current_A_{0.0f};
    uint32_t last_cmd_ms_{0};
    float last_sent_A_{0.0f};

    std::array<uint8_t, kPayloadBufferSize> rx_buf_{};
    std::array<uint8_t, kPayloadBufferSize> tx_buf_{};
};

} // namespace drivers

#include "Vesc.tpp"
