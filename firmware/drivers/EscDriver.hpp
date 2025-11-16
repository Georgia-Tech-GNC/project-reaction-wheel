#pragma once
#include "stm32h7xx_hal.h"
#include <cstdint>

/**
 * @brief ESC driver (UART, VESC protocol).
 *
 * Sends motor current commands over UART using the VESC packet format.
 */
class EscDriver {
public:
    /**
     * @brief Construct driver with UART handle.
     */
    EscDriver(UART_HandleTypeDef* uartHandle);

    /**
     * @brief Prepare UART interface for ESC communication.
     *
     * Does not send any commands; ensures UART is configured.
     */
    bool initialize();

    /**
     * @brief Command motor phase current in amperes.
     *
     * Converts to the ESC’s scaled integer format and transmits a packet.
     *
     * @param amps Desired current (positive or negative).
     * @return true if transmit succeeded.
     */
    bool setCurrent(float amps);

private:
    // UART Handle for the ESC
    UART_HandleTypeDef* huart;

    // Amps -> mAmps
    static constexpr float kCurrentScale = 1000.0f;

    // Packet helper methods
    bool sendPacket(uint8_t commandID,
                    const uint8_t* payload,
                    uint16_t payloadLen);

    uint16_t crc16(const uint8_t* data, uint16_t len);
};