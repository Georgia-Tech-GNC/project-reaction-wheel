#include "platform/stm32h7/console.hpp"

#include <cstring>

#include "platform/stm32h7/config.hpp"
#include "utils/config.hpp"

namespace platform::stm32h7::console {

bool readByte(uint8_t& outByte) {
    auto* uart = consoleUart();
    if (uart == nullptr) {
        return false;
    }

    return HAL_UART_Receive(
               uart,
               &outByte,
               1u,
               cfg::console::rxTimeoutMs
           ) == HAL_OK;
}

void write(const char* text) {
    if (text == nullptr) {
        return;
    }

    auto* uart = consoleUart();
    if (uart == nullptr) {
        return;
    }

    const auto length = std::strlen(text);
    if (length == 0u) {
        return;
    }

    HAL_UART_Transmit(
        uart,
        reinterpret_cast<const uint8_t*>(text),
        static_cast<uint16_t>(length),
        cfg::console::txTimeoutMs
    );
}

} // namespace platform::stm32h7::console
