#include "tasks.hpp"
#include "ring_buffer.hpp"
#include "testing_interface.hpp"
#include "uart_console_ctx.hpp"

static volatile RingBuffer rxBuffer(128);
static UartConsoleCtx consoleCtx;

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

static void uartConsoleTask(void* pvParameters) {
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

void createUartConsoleTask(void) {
    xTaskCreate(uartConsoleTask, "UART Console", stackSize, NULL, taskPriority, NULL);
}