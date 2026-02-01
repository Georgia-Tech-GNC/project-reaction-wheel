#pragma once
#include <cstdint>

struct FirmwareInfo {
  // Firmware info TBD
};

struct Values {
  float amps;
};

struct Config {
  float maxCurrentAmps;
  float maxCurrentAmpsPer_Sec;
  uint32_t commandTimeoutMs;
  bool sendZeroWhenDisarmed;
};