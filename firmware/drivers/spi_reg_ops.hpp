#pragma once

#include <cstddef>
#include <cstdint>
#include <concepts>

#include "drivers/spi_concepts.hpp"

namespace drivers::spi {

// Policy describes how a particular chip encodes SPI register transactions.
template <class Policy>
concept RegPolicy =
    requires {
        // Must be usable as compile-time constants
        Policy::kReadMask;
        Policy::kAddrMask;
        Policy::kDummyBytes;
        Policy::kMaxBurst;
    } &&
    std::convertible_to<decltype(Policy::kReadMask), uint8_t> &&
    std::convertible_to<decltype(Policy::kAddrMask), uint8_t> &&
    std::convertible_to<decltype(Policy::kDummyBytes), std::size_t> &&
    std::convertible_to<decltype(Policy::kMaxBurst), std::size_t>;

    
template <TransferDev Dev, RegPolicy Policy>
inline bool write_reg(Dev& dev, uint8_t reg, uint8_t val) {
    const uint8_t tx[2] = {
        static_cast<uint8_t>(reg & static_cast<uint8_t>(Policy::kAddrMask)),
        val
    };
    return dev.transfer(tx, nullptr, sizeof(tx));
}

template <TransferDev Dev, RegPolicy Policy>
inline bool read_reg(Dev& dev, uint8_t reg, uint8_t& out) {
    static_assert(Policy::kDummyBytes <= 1, "read_reg only supports up to 1 dummy byte");

    if constexpr (Policy::kDummyBytes == 0) {
        uint8_t tx[2] = {
            static_cast<uint8_t>((reg & static_cast<uint8_t>(Policy::kAddrMask)) |
                                 static_cast<uint8_t>(Policy::kReadMask)),
            0x00
        };
        uint8_t rx[2] = {};
        if (!dev.transfer(tx, rx, sizeof(tx))) return false;
        out = rx[1];
        return true;
    } else {
        uint8_t tx[3] = {
            static_cast<uint8_t>((reg & static_cast<uint8_t>(Policy::kAddrMask)) |
                                 static_cast<uint8_t>(Policy::kReadMask)),
            0x00, // dummy
            0x00  // data clock
        };
        uint8_t rx[3] = {};
        if (!dev.transfer(tx, rx, sizeof(tx))) return false;
        out = rx[2];
        return true;
    }
}

template <TransferDev Dev, RegPolicy Policy>
inline bool read_regs(Dev& dev, uint8_t start_reg, uint8_t* buf, std::size_t len) {
    if (len == 0) return true;

    static_assert(Policy::kDummyBytes <= 1, "read_regs only supports up to 1 dummy byte");

    static constexpr std::size_t kMaxBurst = static_cast<std::size_t>(Policy::kMaxBurst);
    if (len > kMaxBurst) return false;

    constexpr std::size_t kMaxDummy = 1;
    uint8_t tx[1 + kMaxDummy + kMaxBurst] = {};
    uint8_t rx[1 + kMaxDummy + kMaxBurst] = {};

    tx[0] = static_cast<uint8_t>((start_reg & static_cast<uint8_t>(Policy::kAddrMask)) |
                                 static_cast<uint8_t>(Policy::kReadMask));
    // tx[1] dummy is already 0 if needed

    const std::size_t total = 1 + static_cast<std::size_t>(Policy::kDummyBytes) + len;
    if (!dev.transfer(tx, rx, total)) return false;

    const std::size_t data_off = 1 + static_cast<std::size_t>(Policy::kDummyBytes);
    for (std::size_t i = 0; i < len; ++i) {
        buf[i] = rx[data_off + i];
    }
    return true;
}

} // namespace drivers::spi