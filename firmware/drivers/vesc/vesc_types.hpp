#include <cstdint>

struct FirmwareInfo {
  // Firmware info TBD
};

struct Values {
  // Telemetry values TBD
};

struct Config {
  float maxCurrentAmps;
  float maxCurrentAmpsPer_Sec;
  uint32_t commandTimeoutMs;
  bool sendZeroWhenDisarmed;
};