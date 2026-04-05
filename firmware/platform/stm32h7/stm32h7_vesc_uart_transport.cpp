#include "platform/stm32h7/stm32h7_vesc_uart_transport.hpp"

#include <algorithm>
#include <cstring>

namespace platform::stm32h7
{

    namespace
    {

        UART_HandleTypeDef g_vesc_test_uart{};

        constexpr uint8_t kStartShort = 2;
        constexpr uint8_t kStartMedium = 3;
        constexpr uint8_t kStartLong = 4;
        constexpr uint8_t kFrameStop = 3;

        void append_be16(uint8_t *out, std::size_t &ind, uint16_t value)
        {
            out[ind++] = static_cast<uint8_t>((value >> 8) & 0xFFu);
            out[ind++] = static_cast<uint8_t>(value & 0xFFu);
        }

        void append_be24(uint8_t *out, std::size_t &ind, uint32_t value)
        {
            out[ind++] = static_cast<uint8_t>((value >> 16) & 0xFFu);
            out[ind++] = static_cast<uint8_t>((value >> 8) & 0xFFu);
            out[ind++] = static_cast<uint8_t>(value & 0xFFu);
        }

        bool uart_rx_ready(UART_HandleTypeDef *huart)
        {
            return __HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE) != RESET;
        }

        void clear_uart_errors(UART_HandleTypeDef *huart)
        {
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE) != RESET)
            {
                __HAL_UART_CLEAR_OREFLAG(huart);
            }
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_NE) != RESET)
            {
                __HAL_UART_CLEAR_NEFLAG(huart);
            }
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_FE) != RESET)
            {
                __HAL_UART_CLEAR_FEFLAG(huart);
            }
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_PE) != RESET)
            {
                __HAL_UART_CLEAR_PEFLAG(huart);
            }
        }

    } // namespace

    VescUartTransport::VescUartTransport(const VescUartTransportConfig &cfg)
        : huart_(cfg.huart), tx_timeout_ms_(cfg.tx_timeout_ms) {}

    bool VescUartTransport::send_payload(std::span<const uint8_t> payload)
    {
        if (huart_ == nullptr || payload.empty() || payload.size() > kMaxPayloadSize)
        {
            return false;
        }

        std::size_t ind = 0;
        if (payload.size() <= 0xFFu)
        {
            tx_frame_[ind++] = kStartShort;
            tx_frame_[ind++] = static_cast<uint8_t>(payload.size());
        }
        else if (payload.size() <= 0xFFFFu)
        {
            tx_frame_[ind++] = kStartMedium;
            append_be16(tx_frame_.data(), ind, static_cast<uint16_t>(payload.size()));
        }
        else
        {
            tx_frame_[ind++] = kStartLong;
            append_be24(tx_frame_.data(), ind, static_cast<uint32_t>(payload.size()));
        }

        std::memcpy(tx_frame_.data() + ind, payload.data(), payload.size());
        ind += payload.size();

        const uint16_t crc = crc16_ccitt_(payload);
        append_be16(tx_frame_.data(), ind, crc);
        tx_frame_[ind++] = kFrameStop;

        const bool ok = HAL_UART_Transmit(huart_, tx_frame_.data(), static_cast<uint16_t>(ind), tx_timeout_ms_) == HAL_OK;
        if (ok)
        {
            ++stats_.tx_frames;
        }
        return ok;
    }

    bool VescUartTransport::recv_payload(uint8_t *out, std::size_t out_cap, std::size_t &out_len)
    {
        out_len = 0;
        if (huart_ == nullptr || out == nullptr || out_cap == 0)
        {
            return false;
        }

        pump_rx_bytes_();
        return try_extract_frame_(out, out_cap, out_len);
    }

    void VescUartTransport::pump_rx_bytes_()
    {
        if (huart_ == nullptr)
        {
            return;
        }

        clear_uart_errors(huart_);

        while (uart_rx_ready(huart_))
        {
            const uint8_t byte = static_cast<uint8_t>(huart_->Instance->RDR & 0xFFu);
            ++stats_.rx_bytes;
            if (rx_size_ >= rx_buf_.size())
            {
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_buf_.size() - 1);
                rx_size_ = rx_buf_.size() - 1;
            }
            rx_buf_[rx_size_++] = byte;
        }
    }

    bool VescUartTransport::try_extract_frame_(uint8_t *out, std::size_t out_cap, std::size_t &out_len)
    {
        while (rx_size_ > 0)
        {
            const uint8_t start = rx_buf_[0];

            std::size_t header_len = 0;
            std::size_t payload_len = 0;
            if (start == kStartShort)
            {
                if (rx_size_ < 2)
                {
                    return false;
                }
                header_len = 2;
                payload_len = rx_buf_[1];
            }
            else if (start == kStartMedium)
            {
                if (rx_size_ < 3)
                {
                    return false;
                }
                header_len = 3;
                payload_len = (static_cast<std::size_t>(rx_buf_[1]) << 8) |
                              static_cast<std::size_t>(rx_buf_[2]);
            }
            else if (start == kStartLong)
            {
                if (rx_size_ < 4)
                {
                    return false;
                }
                header_len = 4;
                payload_len = (static_cast<std::size_t>(rx_buf_[1]) << 16) |
                              (static_cast<std::size_t>(rx_buf_[2]) << 8) |
                              static_cast<std::size_t>(rx_buf_[3]);
            }
            else
            {
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_size_ - 1);
                --rx_size_;
                ++stats_.rx_frame_errors;
                continue;
            }

            const std::size_t frame_len = header_len + payload_len + 2 + 1;
            if (frame_len > rx_buf_.size())
            {
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_size_ - 1);
                --rx_size_;
                ++stats_.rx_frame_errors;
                continue;
            }

            if (rx_size_ < frame_len)
            {
                return false;
            }

            if (rx_buf_[frame_len - 1] != kFrameStop)
            {
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_size_ - 1);
                --rx_size_;
                ++stats_.rx_frame_errors;
                continue;
            }

            const std::span<const uint8_t> payload(rx_buf_.data() + header_len, payload_len);
            const uint16_t crc_expected =
                (static_cast<uint16_t>(rx_buf_[header_len + payload_len]) << 8) |
                static_cast<uint16_t>(rx_buf_[header_len + payload_len + 1]);
            const uint16_t crc_actual = crc16_ccitt_(payload);

            if (crc_actual != crc_expected)
            {
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_size_ - 1);
                --rx_size_;
                ++stats_.rx_crc_errors;
                continue;
            }

            if (payload_len > out_cap)
            {
                std::memmove(rx_buf_.data(), rx_buf_.data() + frame_len, rx_size_ - frame_len);
                rx_size_ -= frame_len;
                ++stats_.rx_payload_too_large;
                continue;
            }

            std::memcpy(out, payload.data(), payload_len);
            out_len = payload_len;
            ++stats_.rx_frames_ok;

            std::memmove(rx_buf_.data(), rx_buf_.data() + frame_len, rx_size_ - frame_len);
            rx_size_ -= frame_len;
            return true;
        }

        return false;
    }

    uint16_t VescUartTransport::crc16_ccitt_(std::span<const uint8_t> data)
    {
        uint16_t crc = 0;
        for (uint8_t byte : data)
        {
            crc ^= static_cast<uint16_t>(byte) << 8;
            for (int i = 0; i < 8; ++i)
            {
                if ((crc & 0x8000u) != 0u)
                {
                    crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
                }
                else
                {
                    crc <<= 1;
                }
            }
        }
        return crc;
    }

    VescUartTransportStats VescUartTransport::stats() const
    {
        return stats_;
    }

    bool init_nucleo_vesc_test_uart_usart1(uint32_t baud_rate)
    {
        RCC_PeriphCLKInitTypeDef periph_clk{};
        periph_clk.PeriphClockSelection = RCC_PERIPHCLK_USART1;
        periph_clk.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;
        if (HAL_RCCEx_PeriphCLKConfig(&periph_clk) != HAL_OK)
        {
            return false;
        }

        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        GPIO_InitTypeDef gpio{};
        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_PULLUP;
        gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOB, &gpio);

        g_vesc_test_uart.Instance = USART1;
        g_vesc_test_uart.Init.BaudRate = baud_rate;
        g_vesc_test_uart.Init.WordLength = UART_WORDLENGTH_8B;
        g_vesc_test_uart.Init.StopBits = UART_STOPBITS_1;
        g_vesc_test_uart.Init.Parity = UART_PARITY_NONE;
        g_vesc_test_uart.Init.Mode = UART_MODE_TX_RX;
        g_vesc_test_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
        g_vesc_test_uart.Init.OverSampling = UART_OVERSAMPLING_16;
        g_vesc_test_uart.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
        g_vesc_test_uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
        g_vesc_test_uart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

        if (HAL_UART_DeInit(&g_vesc_test_uart) != HAL_OK)
        {
            return false;
        }
        if (HAL_UART_Init(&g_vesc_test_uart) != HAL_OK)
        {
            return false;
        }
        if (HAL_UARTEx_SetTxFifoThreshold(&g_vesc_test_uart, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
        {
            return false;
        }
        if (HAL_UARTEx_SetRxFifoThreshold(&g_vesc_test_uart, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
        {
            return false;
        }
        if (HAL_UARTEx_DisableFifoMode(&g_vesc_test_uart) != HAL_OK)
        {
            return false;
        }

        return true;
    }

    std::size_t VescUartTransport::debug_pending_rx_bytes() const
    {
        return rx_size_;
    }

    std::size_t VescUartTransport::debug_copy_rx_prefix(uint8_t *out, std::size_t out_cap) const
    {
        if (out == nullptr || out_cap == 0)
        {
            return 0;
        }

        const std::size_t copy_len = std::min(rx_size_, out_cap);
        std::memcpy(out, rx_buf_.data(), copy_len);
        return copy_len;
    }

    UART_HandleTypeDef *nucleo_vesc_test_uart()
    {
        return &g_vesc_test_uart;
    }

} // namespace platform::stm32h7
