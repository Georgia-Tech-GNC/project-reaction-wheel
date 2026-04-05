#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>

namespace drivers::vesc {

template <class T>
concept Transport = requires(
    T transport,
    std::span<const uint8_t> payload,
    uint8_t* out,
    std::size_t out_cap,
    std::size_t& out_len
) {
    { transport.send_payload(payload) } -> std::same_as<bool>;
    { transport.recv_payload(out, out_cap, out_len) } -> std::same_as<bool>;
};

} // namespace drivers::vesc
