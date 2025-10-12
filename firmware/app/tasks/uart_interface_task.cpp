#include "tasks.hpp"
#include "ring_buffer.hpp"

static RingBuffer rxBuffer(128);

static void uartInterfaceTask(void* pvParameters) {
    while (true) {
        // Task loop
        char command[128];
        int len = 0;
        for (int i = 0; i < 128; ++i) {
            if (rxBuffer.pop(&command[i])) {
                len++;
            } else {
                break;
            }
        }

        if (len == 0) {
          continue;
        }
    }
}

const int stackSize = 256;
const int taskPriority = 1;

void createUartInterfaceTask(void) {
    // Implementation of the UART interface task creation
    xTaskCreate(uartInterfaceTask, "UART Interface", stackSize, NULL, taskPriority, NULL);
}