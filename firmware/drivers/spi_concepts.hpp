#pragma once

#include <cstddef>
#include <cstdint>
#include <concepts>

namespace drivers::spi {

// Bus-level SPI device contract.
template <class T>
concept TransferDev = requires(T dev,
                               const uint8_t* tx,
                               uint8_t* rx,
                               std::size_t len,
                               uint32_t ms) {
    // One SPI transaction (full-duplex). If tx is nullptr, transmit 0x00.
    // If rx is nullptr, ignore received bytes.
    { dev.transfer(tx, rx, len) } -> std::same_as<bool>;

    // One SPI transfer phase while CS remains asserted by the caller.
    { dev.transfer_no_cs(tx, rx, len) } -> std::same_as<bool>;

    // Timing delay used during reset/polling
    { dev.delay_ms(ms) } -> std::same_as<void>;
};

} // namespace drivers::spi
