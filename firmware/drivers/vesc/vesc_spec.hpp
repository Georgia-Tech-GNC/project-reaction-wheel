#pragma once
#include <cstddef>
#include <cstdint>
#include <span>

class Spec {
  static size_t buildFwVersion(uint8_t* out, size_t cap);
  static size_t buildGetValues(uint8_t* out, size_t cap);
  static size_t buildSetCurrent(float amps, uint8_t* out, size_t cap);

  static bool parseFwVersion(std::span<const uint8_t> payload, FirmwareInfo& out);
  static bool parseGetValues(std::span<const uint8_t> payload, Values& out);
};