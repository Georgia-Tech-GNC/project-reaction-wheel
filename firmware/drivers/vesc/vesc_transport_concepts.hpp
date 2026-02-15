#pragma once
#include <concepts>
#include <span>

template <class T>
concept VescTransport = requires(
  T transport, 
  std::span<const uint8_t> payload, 
  uint8_t* out, size_t outCap, 
  size_t& outLen
) {
  {
    transport.sendPayload(payload)
  } -> std::same_as<bool>;

  {
    transport.receivePayload(out, outCap, outLen)
  } -> std::same_as<bool>;
};