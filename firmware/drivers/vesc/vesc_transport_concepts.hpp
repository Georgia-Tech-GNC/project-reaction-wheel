#include <concepts>

template <class T>
concept VescTransport = requires(
  T transport, 
  std::span<const uint8_t> payload, 
  uint8_t* out, size_t out_cap, 
  size_t& out_len
) {
  {
    transport.send_payload(payload)
  } -> std::same_as<bool>;

  {
    transport.receive_payload(out, out_cap, out_len)
  } -> std::same_as<bool>;
};