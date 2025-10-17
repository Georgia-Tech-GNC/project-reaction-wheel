#include "tasks.hpp"
#include "ring_buffer.hpp"
#include "testing_interface.hpp"

static RingBuffer rxBuffer(128);

int parseCommand(const char* command, int length) {
    int len = 0;
    for (int i = 0; i < length; ++i) {
        if (rxBuffer.pop(&command[i])) {
            if (command[i] == '\n' || command[i] == '\r') {
                break;
            }
            len++;
        } else {
            break;
        }
    }
    
    return len;
}

static void uartInterfaceTask(void* pvParameters) {
    while (true) {
        char command[128];
        int len = parseCommand(command, sizeof(command));

        if (len == 0) {
          continue;
        }

        executeCommand(command, len);
    }
}

const int stackSize = 256;
const int taskPriority = 1;

void createUartInterfaceTask(void) {
    xTaskCreate(uartInterfaceTask, "UART Interface", stackSize, NULL, taskPriority, NULL);
}