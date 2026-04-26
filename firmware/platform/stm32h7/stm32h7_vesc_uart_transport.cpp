#include "platform/stm32h7/stm32h7_vesc_uart_transport.hpp"

#include <algorithm>
#include <cstring>
#include <cstdio>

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
            bool result = __HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE) != RESET;
            // Only print when state changes or periodically
            static bool last_ready = false;
            if (result != last_ready) {
                std::printf("[VESC] UART_FLAG_RXNE changed: %d (huart=%p, instance=%p)\r\n", 
                           result, 
                           static_cast<void*>(huart),
                           static_cast<void*>(huart ? huart->Instance : nullptr));
                last_ready = result;
            }
            return result;
        }

        void clear_uart_errors(UART_HandleTypeDef *huart)
        {
            bool had_error = false;
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE) != RESET)
            {
                std::printf("[VESC] ERROR: UART_FLAG_ORE (Overrun Error) detected\r\n");
                __HAL_UART_CLEAR_OREFLAG(huart);
                had_error = true;
            }
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_NE) != RESET)
            {
                std::printf("[VESC] ERROR: UART_FLAG_NE (Noise Error) detected\r\n");
                __HAL_UART_CLEAR_NEFLAG(huart);
                had_error = true;
            }
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_FE) != RESET)
            {
                std::printf("[VESC] ERROR: UART_FLAG_FE (Frame Error) detected\r\n");
                __HAL_UART_CLEAR_FEFLAG(huart);
                had_error = true;
            }
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_PE) != RESET)
            {
                std::printf("[VESC] ERROR: UART_FLAG_PE (Parity Error) detected\r\n");
                __HAL_UART_CLEAR_PEFLAG(huart);
                had_error = true;
            }
            // Clear TC flag if set - it's a normal status flag, not an error
            if (__HAL_UART_GET_FLAG(huart, UART_FLAG_TC) != RESET) {
                __HAL_UART_CLEAR_FLAG(huart, UART_FLAG_TC);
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

        // Debug print to verify exactly what we're sending
        std::printf("[VESC] TX Frame (%lu bytes): ", static_cast<unsigned long>(ind));
        for (std::size_t i = 0; i < ind; ++i) {
            std::printf("%02X ", tx_frame_[i]);
        }
        std::printf("\r\n");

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
            std::printf("[VESC] ERROR: Invalid input to recv_payload (huart=%p, out=%p, out_cap=%lu)\r\n",
                       static_cast<void*>(huart_),
                       static_cast<void*>(out),
                       static_cast<unsigned long>(out_cap));
            return false;
        }

        // Periodic UART hardware configuration check
        static uint32_t recv_call_count = 0;
        if ((recv_call_count++ % 1000) == 0) {
            std::printf("[VESC] recv_payload UART HW check (call=%lu):\r\n", 
                       static_cast<unsigned long>(recv_call_count));
            std::printf("  - Instance: %p\r\n", static_cast<void*>(huart_->Instance));
            if (huart_->Instance != nullptr) {
                // Print ISR status register
                uint32_t isr = huart_->Instance->ISR;
                std::printf("  - ISR flags: RXNE=%d PE=%d FE=%d NE=%d ORE=%d IDLE=%d TC=%d TXE=%d (raw=0x%08lX)\r\n",
                           (isr & USART_ISR_RXNE_RXFNE) != 0,
                           (isr & USART_ISR_PE) != 0,
                           (isr & USART_ISR_FE) != 0,
                           (isr & USART_ISR_NE) != 0,
                           (isr & USART_ISR_ORE) != 0,
                           (isr & USART_ISR_IDLE) != 0,
                           (isr & USART_ISR_TC) != 0,
                           (isr & USART_ISR_TXE_TXFNF) != 0,
                           static_cast<unsigned long>(isr));
                // Print CR1 to see if RX is enabled
                uint32_t cr1 = huart_->Instance->CR1;
                std::printf("  - CR1: RE=%d TE=%d (raw=0x%08lX)\r\n",
                           (cr1 & USART_CR1_RE) != 0,
                           (cr1 & USART_CR1_TE) != 0,
                           static_cast<unsigned long>(cr1));
            }
        }

        pump_rx_bytes_();
        const bool extracted = try_extract_frame_(out, out_cap, out_len);
        
        if (!extracted) {
            static uint32_t no_frame_count = 0;
            if ((no_frame_count++ % 500) == 0) {
                std::printf("[VESC] recv_payload: no frame extracted yet (rx_size_=%lu, no_frame_count=%lu, total_rx_bytes=%lu)\r\n",
                           static_cast<unsigned long>(rx_size_),
                           static_cast<unsigned long>(no_frame_count),
                           static_cast<unsigned long>(stats_.rx_bytes));
            }
        }
        
        return extracted;
    }

    void VescUartTransport::pump_rx_bytes_()
    {
        if (huart_ == nullptr)
        {
            std::printf("[VESC] ERROR: nullptr huart in pump_rx_bytes_\r\n");
            return;
        }

        if (huart_->Instance == nullptr)
        {
            std::printf("[VESC] ERROR: nullptr huart->Instance in pump_rx_bytes_\r\n");
            return;
        }

        clear_uart_errors(huart_);

        // Periodic debug: print UART state and diagnose RX issue
        static uint32_t pump_call_count = 0;
        if ((pump_call_count++ % 500) == 0) {
            std::printf("[VESC] pump_rx_bytes_ UART state check:\r\n");
            std::printf("  - UART_FLAG_RXNE: %d\r\n", __HAL_UART_GET_FLAG(huart_, UART_FLAG_RXNE) != RESET);
            std::printf("  - UART_FLAG_IDLE: %d\r\n", __HAL_UART_GET_FLAG(huart_, UART_FLAG_IDLE) != RESET);
            std::printf("  - UART_FLAG_TC: %d\r\n", __HAL_UART_GET_FLAG(huart_, UART_FLAG_TC) != RESET);
            std::printf("  - UART_FLAG_TXE: %d\r\n", __HAL_UART_GET_FLAG(huart_, UART_FLAG_TXE) != RESET);
            std::printf("  - State: %u\r\n", huart_->RxState);
            std::printf("  - gState: %u\r\n", huart_->gState);
            std::printf("  - RxXferSize: %u\r\n", huart_->RxXferSize);
            std::printf("  - RxXferCount: %u\r\n", huart_->RxXferCount);
            
            // Read raw ISR register for complete status
            uint32_t isr_raw = huart_->Instance->ISR;
            std::printf("  - ISR raw: 0x%08lX\r\n", static_cast<unsigned long>(isr_raw));
            
            // Read raw RDR even if RXNE is 0 - might contain stale data
            uint32_t rdr_raw = huart_->Instance->RDR;
            std::printf("  - RDR raw: 0x%02lX (even if RXNE=0)\r\n", rdr_raw & 0xFFu);
            
            // Diagnostic: check if RX pin might be stuck
            std::printf("  - DIAGNOSTIC: No activity detected on RX (IDLE=1, RXNE=0)\r\n");
            std::printf("    Check: ESC power, baud rate, RX pin connection, ESC TX output\r\n");
        }

        uint32_t bytes_read = 0;
        while (uart_rx_ready(huart_))
        {
            const uint8_t byte = static_cast<uint8_t>(huart_->Instance->RDR & 0xFFu);
            ++stats_.rx_bytes;
            ++bytes_read;
            std::printf("[VESC] RX byte %lu: 0x%02X (buffer size: %lu/%lu)\r\n",
                       static_cast<unsigned long>(bytes_read),
                       static_cast<unsigned>(byte),
                       static_cast<unsigned long>(rx_size_),
                       static_cast<unsigned long>(rx_buf_.size()));
            
            if (rx_size_ >= rx_buf_.size())
            {
                std::printf("[VESC] WARN: RX buffer overflow, shifting data back\r\n");
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_buf_.size() - 1);
                rx_size_ = rx_buf_.size() - 1;
            }
            rx_buf_[rx_size_++] = byte;
        }
        
        if (bytes_read > 0) {
            std::printf("[VESC] pump_rx_bytes_: read %lu bytes, total pending: %lu\r\n",
                       static_cast<unsigned long>(bytes_read),
                       static_cast<unsigned long>(rx_size_));
        }
    }

    bool VescUartTransport::try_extract_frame_(uint8_t *out, std::size_t out_cap, std::size_t &out_len)
    {
        if (rx_size_ > 0) {
            std::printf("[VESC] try_extract_frame_: out=%p, out_cap=%lu, rx_size_=%lu, first_byte=0x%02X\r\n",
                       static_cast<void*>(out),
                       static_cast<unsigned long>(out_cap),
                       static_cast<unsigned long>(rx_size_),
                       static_cast<unsigned>(rx_buf_[0]));
        }

        while (rx_size_ > 0)
        {
            const uint8_t start = rx_buf_[0];

            std::size_t header_len = 0;
            std::size_t payload_len = 0;
            if (start == kStartShort)
            {
                if (rx_size_ < 2)
                {
                    std::printf("[VESC] DEBUG: kStartShort detected but need 2 bytes, have %lu\r\n",
                               static_cast<unsigned long>(rx_size_));
                    return false;
                }
                header_len = 2;
                payload_len = rx_buf_[1];
                std::printf("[VESC] Frame: kStartShort, payload_len=%lu\r\n",
                           static_cast<unsigned long>(payload_len));
            }
            else if (start == kStartMedium)
            {
                if (rx_size_ < 3)
                {
                    std::printf("[VESC] DEBUG: kStartMedium detected but need 3 bytes, have %lu\r\n",
                               static_cast<unsigned long>(rx_size_));
                    return false;
                }
                header_len = 3;
                payload_len = (static_cast<std::size_t>(rx_buf_[1]) << 8) |
                              static_cast<std::size_t>(rx_buf_[2]);
                std::printf("[VESC] Frame: kStartMedium, payload_len=%lu\r\n",
                           static_cast<unsigned long>(payload_len));
            }
            else if (start == kStartLong)
            {
                if (rx_size_ < 4)
                {
                    std::printf("[VESC] DEBUG: kStartLong detected but need 4 bytes, have %lu\r\n",
                               static_cast<unsigned long>(rx_size_));
                    return false;
                }
                header_len = 4;
                payload_len = (static_cast<std::size_t>(rx_buf_[1]) << 16) |
                              (static_cast<std::size_t>(rx_buf_[2]) << 8) |
                              static_cast<std::size_t>(rx_buf_[3]);
                std::printf("[VESC] Frame: kStartLong, payload_len=%lu\r\n",
                           static_cast<unsigned long>(payload_len));
            }
            else
            {
                std::printf("[VESC] DEBUG: Invalid start byte 0x%02X, skipping\r\n",
                           static_cast<unsigned>(start));
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_size_ - 1);
                --rx_size_;
                ++stats_.rx_frame_errors;
                continue;
            }

            const std::size_t frame_len = header_len + payload_len + 2 + 1;
            std::printf("[VESC] Expected frame_len=%lu (header=%lu + payload=%lu + crc=2 + stop=1)\r\n",
                       static_cast<unsigned long>(frame_len),
                       static_cast<unsigned long>(header_len),
                       static_cast<unsigned long>(payload_len));
            
            if (frame_len > rx_buf_.size())
            {
                std::printf("[VESC] WARN: frame_len %lu exceeds buffer size %lu, dropping byte\r\n",
                           static_cast<unsigned long>(frame_len),
                           static_cast<unsigned long>(rx_buf_.size()));
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_size_ - 1);
                --rx_size_;
                ++stats_.rx_frame_errors;
                continue;
            }

            if (rx_size_ < frame_len)
            {
                std::printf("[VESC] DEBUG: Incomplete frame, have %lu bytes, need %lu\r\n",
                           static_cast<unsigned long>(rx_size_),
                           static_cast<unsigned long>(frame_len));
                return false;
            }

            if (rx_buf_[frame_len - 1] != kFrameStop)
            {
                std::printf("[VESC] WARN: Invalid frame stop byte 0x%02X (expected 0x%02X), dropping\r\n",
                           static_cast<unsigned>(rx_buf_[frame_len - 1]),
                           static_cast<unsigned>(kFrameStop));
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
                std::printf("[VESC] WARN: CRC mismatch! expected=0x%04X, actual=0x%04X\r\n",
                           static_cast<unsigned>(crc_expected),
                           static_cast<unsigned>(crc_actual));
                std::memmove(rx_buf_.data(), rx_buf_.data() + 1, rx_size_ - 1);
                --rx_size_;
                ++stats_.rx_crc_errors;
                continue;
            }

            if (payload_len > out_cap)
            {
                std::printf("[VESC] WARN: Payload too large: %lu > %lu\r\n",
                           static_cast<unsigned long>(payload_len),
                           static_cast<unsigned long>(out_cap));
                std::memmove(rx_buf_.data(), rx_buf_.data() + frame_len, rx_size_ - frame_len);
                rx_size_ -= frame_len;
                ++stats_.rx_payload_too_large;
                continue;
            }

            std::printf("[VESC] SUCCESS: Extracted valid frame, payload_len=%lu, cmd_id=0x%02X\r\n",
                       static_cast<unsigned long>(payload_len),
                       static_cast<unsigned>(payload[0]));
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
        std::printf("[VESC] Initializing USART1 at %lu baud\r\n", static_cast<unsigned long>(baud_rate));
        
        // Enable HSI to use it as an isolated, stable clock source for USART1
        __HAL_RCC_HSI_ENABLE();
        while (__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY) == RESET) {}

        RCC_PeriphCLKInitTypeDef periph_clk{};
        periph_clk.PeriphClockSelection = RCC_PERIPHCLK_USART16;
        periph_clk.Usart16ClockSelection = RCC_USART16CLKSOURCE_HSI;
        if (HAL_RCCEx_PeriphCLKConfig(&periph_clk) != HAL_OK)
        {
            std::printf("[VESC] ERROR: HAL_RCCEx_PeriphCLKConfig failed\r\n");
            return false;
        }
        std::printf("[VESC] RCC peripheral clock configured to HSI\r\n");

        __HAL_RCC_USART1_CLK_ENABLE();
        std::printf("[VESC] USART1 clock enabled\r\n");
        
        __HAL_RCC_GPIOB_CLK_ENABLE();
        std::printf("[VESC] GPIOB clock enabled\r\n");

        // Print the perceived peripheral clock to ensure baud rate calculation is correct
        uint32_t uart_clock = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_USART16);
        std::printf("[VESC] USART1 clock source freq: %lu Hz\r\n", static_cast<unsigned long>(uart_clock));
        // The HAL_RCCEx_GetPeriphCLKFreq API does not support USARTs on the H7 and always returns 0.
        std::printf("[VESC] USART1 clock source forced to HSI (%lu Hz)\r\n", static_cast<unsigned long>(HSI_VALUE));

        GPIO_InitTypeDef gpio{};
        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pull = GPIO_PULLUP;
        gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOB, &gpio);
        std::printf("[VESC] GPIO pins PB6/PB7 configured for USART1\r\n");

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
            std::printf("[VESC] ERROR: HAL_UART_DeInit failed\r\n");
            return false;
        }
        std::printf("[VESC] UART deinitialized\r\n");
        
        if (HAL_UART_Init(&g_vesc_test_uart) != HAL_OK)
        {
            std::printf("[VESC] ERROR: HAL_UART_Init failed\r\n");
            return false;
        }
        std::printf("[VESC] UART initialized (instance=%p)\r\n", 
                   static_cast<void*>(g_vesc_test_uart.Instance));
        
        if (HAL_UARTEx_SetTxFifoThreshold(&g_vesc_test_uart, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
        {
            std::printf("[VESC] ERROR: HAL_UARTEx_SetTxFifoThreshold failed\r\n");
            return false;
        }
        std::printf("[VESC] TX FIFO threshold set\r\n");
        
        if (HAL_UARTEx_SetRxFifoThreshold(&g_vesc_test_uart, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
        {
            std::printf("[VESC] ERROR: HAL_UARTEx_SetRxFifoThreshold failed\r\n");
            return false;
        }
        std::printf("[VESC] RX FIFO threshold set\r\n");
        
        if (HAL_UARTEx_DisableFifoMode(&g_vesc_test_uart) != HAL_OK)
        {
            std::printf("[VESC] ERROR: HAL_UARTEx_DisableFifoMode failed\r\n");
            return false;
        }
        std::printf("[VESC] FIFO mode disabled\r\n");

        // Verify UART hardware configuration
        std::printf("[VESC] UART Hardware Config Verification:\r\n");
        if (g_vesc_test_uart.Instance != nullptr) {
            uint32_t cr1 = g_vesc_test_uart.Instance->CR1;
            uint32_t isr = g_vesc_test_uart.Instance->ISR;
            
            std::printf("  - CR1 (0x%08lX): TE=%d RE=%d RXNEIE=%d FIFOEN=%d\r\n",
                       static_cast<unsigned long>(cr1),
                       (cr1 & USART_CR1_TE) != 0,
                       (cr1 & USART_CR1_RE) != 0,
                       (cr1 & USART_CR1_RXNEIE) != 0,
                       (cr1 & USART_CR1_FIFOEN) != 0);
            std::printf("  - ISR (0x%08lX): RXNE=%d TXE=%d TC=%d IDLE=%d\r\n",
                       static_cast<unsigned long>(isr),
                       (isr & USART_ISR_RXNE_RXFNE) != 0,
                       (isr & USART_ISR_TXE_TXFNF) != 0,
                       (isr & USART_ISR_TC) != 0,
                       (isr & USART_ISR_IDLE) != 0);
        }

        std::printf("[VESC] USART1 initialization completed successfully\r\n");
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
