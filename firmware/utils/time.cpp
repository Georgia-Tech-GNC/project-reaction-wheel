#include "time.hpp"
#include <chrono>

uint64_t getMs() {
  auto now = std::chrono::system_clock::now();
  auto epoch_duration = now.time_since_epoch();
  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(epoch_duration);
  return ms.count();
}

TickType_t frequencyToPeriod(uint32_t freq) {
  return TICK_RATE_HZ / freq;
}