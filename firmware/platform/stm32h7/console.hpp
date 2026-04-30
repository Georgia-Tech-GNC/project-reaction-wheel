#pragma once

#include <cstdint>

namespace platform::stm32h7::console {

bool readByte(uint8_t& outByte);
void write(const char* text);

} // namespace platform::stm32h7::console
