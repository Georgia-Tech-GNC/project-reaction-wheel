#include "time.hpp"
#include <chrono>
#include "FreeRTOS.h"

uint64_t getMs() {
  return static_cast<uint64_t>(xTaskGetTickCount()) * portTICK_PERIOD_MS;
} 

constexpr TickType_t frequencyToTickPeriod(uint32_t freq) {
  return configTICK_RATE_HZ / freq;
}