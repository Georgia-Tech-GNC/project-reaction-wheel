#include "baremetal_uart_test.hpp"

#include "stm32h7xx_hal.h"

#include <cstdio>

void runBaremetalUartTest(void) {
    std::printf("\r\n=== Bare-metal UART test starting ===\r\n");
    std::printf("If you can read this, printf over ST-LINK VCP is working.\r\n");

    uint32_t counter = 0;
    while (true) {
        std::printf("[UART TEST] heartbeat %lu\r\n",
                    static_cast<unsigned long>(counter++));
        HAL_Delay(1000);
    }
}