#include <cstdint>

struct FirmwareInfo {
  // Firmware info TBD
};

struct Values {
  // Telemetry values TBD
};

struct Config {
  float max_current_amps;
  float max_current_amps_per_sec;
  uint32_t command_timeout_ms;
  bool send_zero_when_disarmed;
};