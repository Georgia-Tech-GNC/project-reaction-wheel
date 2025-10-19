#include "time.hpp"
#include <chrono>

uint64_t getMs() {
  return static_cast<uint64_t>(xTaskGetTickCount()) * portTICK_PERIOD_MS;
} 

TickType_t frequencyToTickPeriod(uint32_t freq) {
  return configTICK_RATE_HZ / freq;
}