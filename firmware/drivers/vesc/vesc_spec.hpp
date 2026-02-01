#include <cstddef>
#include <cstdint>
#include <span>

class Spec {
  static size_t build_fw_version(uint8_t* out, size_t cap);
  static size_t build_get_values(uint8_t* out, size_t cap);
  static size_t build_set_current(float amps, uint8_t* out, size_t cap);

  static bool parse_fw_version(std::span<const uint8_t> payload, FirmwareInfo& out);
  static bool parse_get_values(std::span<const uint8_t> payload, Values& out);
};