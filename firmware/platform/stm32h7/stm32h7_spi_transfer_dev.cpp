// firmware/platform/stm32h7/stm32h7_spi_transfer_dev.cpp
#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"

#include <algorithm>
#include <array>

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
}

namespace platform::stm32h7 {
namespace {

// Ensures CS is always released, even on early return from a failed transfer.
class CsGuard {
public:
    explicit CsGuard(SpiTransferDev& dev) : dev_(dev) {
        dev_.cs_low();
    }

    ~CsGuard() {
        dev_.cs_high();
    }

    CsGuard(const CsGuard&) = delete;
    CsGuard& operator=(const CsGuard&) = delete;

private:
    SpiTransferDev& dev_;
};

} // namespace

SpiTransferDev::SpiTransferDev(const Config& cfg)
    : hspi_(cfg.hspi),
      cs_port_(cfg.cs_port),
      cs_pin_(cfg.cs_pin),
      spi_timeout_ms_(cfg.spi_timeout_ms) {
    configASSERT(hspi_ != nullptr);
    configASSERT(cs_port_ != nullptr);
}

bool SpiTransferDev::transfer(const uint8_t* tx, uint8_t* rx, std::size_t len) {
    if (len == 0U) {
        return true;
    }

    CsGuard guard(*this);

    if (tx != nullptr && rx != nullptr) {
        return transfer_txrx(tx, rx, len);
    }

    if (tx != nullptr && rx == nullptr) {
        return transfer_tx_only(tx, len);
    }

    if (tx == nullptr && rx != nullptr) {
        return transfer_rx_only(rx, len);
    }

    return transfer_ignore_both(len);
}

void SpiTransferDev::delay_ms(uint32_t ms) {
    if (ms == 0U) {
        return;
    }

    // Sensor init may run before the scheduler starts, so we need a fallback.
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        HAL_Delay(ms);
        return;
    }

    const TickType_t ticks = pdMS_TO_TICKS(ms);
    vTaskDelay((ticks > 0U) ? ticks : 1U);
}

void SpiTransferDev::cs_low() {
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);
}

void SpiTransferDev::cs_high() {
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);
}

bool SpiTransferDev::transfer_txrx(const uint8_t* tx, uint8_t* rx, std::size_t len) {
    std::size_t offset = 0U;

    while (offset < len) {
        // HAL takes a uint16_t transfer length, so large transactions must be chunked.
        const std::size_t chunk = std::min<std::size_t>(len - offset, 0xFFFFu);

        auto* tx_ptr = const_cast<uint8_t*>(tx + offset);
        auto* rx_ptr = rx + offset;

        if (HAL_SPI_TransmitReceive(
                hspi_,
                tx_ptr,
                rx_ptr,
                static_cast<uint16_t>(chunk),
                spi_timeout_ms_) != HAL_OK) {
            return false;
        }

        offset += chunk;
    }

    return true;
}

bool SpiTransferDev::transfer_tx_only(const uint8_t* tx, std::size_t len) {
    std::size_t offset = 0U;

    while (offset < len) {
        const std::size_t chunk = std::min<std::size_t>(len - offset, 0xFFFFu);

        auto* tx_ptr = const_cast<uint8_t*>(tx + offset);

        if (HAL_SPI_Transmit(
                hspi_,
                tx_ptr,
                static_cast<uint16_t>(chunk),
                spi_timeout_ms_) != HAL_OK) {
            return false;
        }

        offset += chunk;
    }

    return true;
}

bool SpiTransferDev::transfer_rx_only(uint8_t* rx, std::size_t len) {
    // SPI reads are really transmit-receive operations: master must send dummy bytes
    // to generate clock edges while collecting the slave response.
    std::array<uint8_t, kChunkSize> dummy_tx{};
    dummy_tx.fill(kDummyByte);

    std::size_t offset = 0U;

    while (offset < len) {
        const std::size_t chunk = std::min(kChunkSize, len - offset);

        if (HAL_SPI_TransmitReceive(
                hspi_,
                dummy_tx.data(),
                rx + offset,
                static_cast<uint16_t>(chunk),
                spi_timeout_ms_) != HAL_OK) {
            return false;
        }

        offset += chunk;
    }

    return true;
}

bool SpiTransferDev::transfer_ignore_both(std::size_t len) {
    // This case is uncommon, but the concept allows it, so we define it as
    // "generate len clocked bytes and ignore any received data."
    std::array<uint8_t, kChunkSize> dummy_tx{};
    dummy_tx.fill(kDummyByte);

    std::size_t remaining = len;

    while (remaining > 0U) {
        const std::size_t chunk = std::min(kChunkSize, remaining);

        if (HAL_SPI_Transmit(
                hspi_,
                dummy_tx.data(),
                static_cast<uint16_t>(chunk),
                spi_timeout_ms_) != HAL_OK) {
            return false;
        }

        remaining -= chunk;
    }

    return true;
}

} // namespace platform::stm32h7