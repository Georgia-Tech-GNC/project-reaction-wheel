// firmware/platform/stm32h7/stm32h7_spi_transfer_dev.hpp
#pragma once

#include <cstddef>
#include <cstdint>

#include "spi.h"
#include "gpio.h"

namespace platform::stm32h7 {

class SpiTransferDev {
public:
    struct Config {
        SPI_HandleTypeDef* hspi;
        GPIO_TypeDef* cs_port;
        uint16_t cs_pin;
        uint32_t spi_timeout_ms = 100;
    };

    explicit SpiTransferDev(const Config& cfg);

    // Executes one CS-framed SPI transaction.
    // Supports:
    //   tx != nullptr, rx != nullptr : full-duplex exchange
    //   tx != nullptr, rx == nullptr : write-only
    //   tx == nullptr, rx != nullptr : read-only via dummy clocks
    //   tx == nullptr, rx == nullptr : just clock bytes out and ignore everything
    bool transfer(const uint8_t* tx, uint8_t* rx, std::size_t len);

    // Uses FreeRTOS delay after scheduler start, HAL_Delay before that.
    void delay_ms(uint32_t ms);

private:
    static constexpr std::size_t kChunkSize = 32;
    static constexpr uint8_t kDummyByte = 0x00;

    SPI_HandleTypeDef* hspi_;
    GPIO_TypeDef* cs_port_;
    uint16_t cs_pin_;
    uint32_t spi_timeout_ms_;

    void cs_low();
    void cs_high();

    bool transfer_txrx(const uint8_t* tx, uint8_t* rx, std::size_t len);
    bool transfer_tx_only(const uint8_t* tx, std::size_t len);
    bool transfer_rx_only(uint8_t* rx, std::size_t len);
    bool transfer_ignore_both(std::size_t len);
};

} // namespace platform::stm32h7