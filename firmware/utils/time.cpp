#include "utils/time.hpp"

TickType_t frequencyToTickPeriod(uint32_t freq) {
  const uint32_t tickRate = configTICK_RATE_HZ;
  TickType_t ticks = (tickRate + (freq / 2u)) / freq;
  return (ticks == 0) ? 1 : ticks;
}

bool initHighResolutionTimebase() {
  return false;
}

uint32_t highResolutionTimeUs() {
  return 0u;
}
