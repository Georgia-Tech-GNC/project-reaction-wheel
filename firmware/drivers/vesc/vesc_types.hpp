#pragma once
#include <cstdint>

struct FirmwareInfo {
  // Firmware info TBD
};

struct Values {
  uint8_t command;
  float amps;
};

struct Config {
  float maxCurrentAmps;
  float maxCurrentAmpsPer_Sec;
  uint32_t commandTimeoutMs;
  bool sendZeroWhenDisarmed;
};