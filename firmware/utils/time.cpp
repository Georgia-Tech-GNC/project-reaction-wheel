#include "time.hpp"

uint32_t getMs() {
  return HAL_GetTick();
}