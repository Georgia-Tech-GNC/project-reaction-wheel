#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "main.h"

namespace platform::stm32h7 {

struct VescUartTransportConfig {
    UART_HandleTypeDef* huart{nullptr};
    uint32_t tx_timeout_ms{20};
};

struct VescUartTransportStats {
    uint32_t tx_frames{0};
    uint32_t rx_bytes{0};
    uint32_t rx_frames_ok{0};
    uint32_t rx_crc_errors{0};
    uint32_t rx_frame_errors{0};
    uint32_t rx_payload_too_large{0};
};

class VescUartTransport {
public:
    static constexpr std::size_t kMaxPayloadSize = 256;
    static constexpr std::size_t kRxBufferSize = 512;
    static constexpr std::size_t kTxFrameSize = 4 + kMaxPayloadSize + 2 + 1;

    explicit VescUartTransport(const VescUartTransportConfig& cfg);

    bool send_payload(std::span<const uint8_t> payload);
    bool recv_payload(uint8_t* out, std::size_t out_cap, std::size_t& out_len);
    VescUartTransportStats stats() const;

    std::size_t debug_pending_rx_bytes() const;
    std::size_t debug_copy_rx_prefix(uint8_t* out, std::size_t out_cap) const;

private:
    void pump_rx_bytes_();
    bool try_extract_frame_(uint8_t* out, std::size_t out_cap, std::size_t& out_len);

    static uint16_t crc16_ccitt_(std::span<const uint8_t> data);

    UART_HandleTypeDef* huart_{nullptr};
    uint32_t tx_timeout_ms_{20};

    std::array<uint8_t, kRxBufferSize> rx_buf_{};
    std::size_t rx_size_{0};

    std::array<uint8_t, kTxFrameSize> tx_frame_{};
    VescUartTransportStats stats_{};
};

bool init_nucleo_vesc_test_uart_usart1(uint32_t baud_rate = 115200);
UART_HandleTypeDef* nucleo_vesc_test_uart();

} // namespace platform::stm32h7
