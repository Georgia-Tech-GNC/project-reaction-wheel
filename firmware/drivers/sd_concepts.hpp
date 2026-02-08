// sd_concepts.hpp
#pragma once

#include <cstddef>   // std::byte
#include <cstdint>   // uint32_t, uint64_t
#include <concepts>  // std::same_as
#include <span>      // std::span

#include "sd_types.hpp"  // SdStatus

namespace drivers::sd {

// Layer 1 boundary: MCU-/HAL-specific transport for SD (SDMMC, SPI, etc.).
template <class T>
concept SdTransport = requires(T t,
                               uint32_t lba,
                               uint32_t nblocks,
                               std::span<std::byte> rd,
                               std::span<const std::byte> wr) {
    { t.init() } -> std::same_as<SdStatus>;

    { t.block_size_bytes() } -> std::same_as<uint32_t>;
    { t.block_count() }      -> std::same_as<uint64_t>;

    { t.read_blocks(lba, nblocks, rd) }  -> std::same_as<SdStatus>;
    { t.write_blocks(lba, nblocks, wr) } -> std::same_as<SdStatus>;
};

// Optional features expressed as separate concepts.

template <class T>
concept SdTransportDeinit = requires(T t) {
    { t.deinit() } -> std::same_as<SdStatus>;
};

template <class T>
concept SdTransportCardDetect = requires(T t) {
    { t.is_present() } -> std::same_as<bool>;
};

} // namespace drivers::sd