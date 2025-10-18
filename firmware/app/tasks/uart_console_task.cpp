#include "tasks.hpp"
#include "ring_buffer.hpp"
#include "testing_interface.hpp"
#include "uart_console_ctx.hpp"

volatile RingBuffer rxBuffer(128);
UartConsoleCtx consoleCtx;

SemaphoreHandle_t uartMutexHandle;
StaticSemaphore_t uartMutexBuffer;

void sendMessage(std::string msg, ...) {
    char formattedMsg[256];
    va_list args;
    va_start(args, msg);
    vsnprintf(formattedMsg, sizeof(formattedMsg), msg.c_str(), args);
    va_end(args);

    xSemaphoreTake(uartMutexHandle, portMAX_DELAY);
    for (const char* p = formattedMsg; *p != '\0'; ++p) {
        HAL_UART_Transmit(&huart3, (uint8_t*)p, 1, HAL_MAX_DELAY);
    }
    xSemaphoreGive(uartMutexHandle);
}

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

void uartConsoleTask(void* pvParameters) {
    while (true) {
        char command[128];
        int len = parseCommand(command, sizeof(command));

        if (len == 0) {
          continue;
        }

        executeCommand(command, len, consoleCtx, sendMessage);
    }
}

uint8_t rxByte;

void uartConsoleRxStart(void) {
    HAL_UART_Receive_IT(&huart3, &rxByte, 1);
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
    if (huart->Instance == USART3) {
        rxBuffer.push(rxByte);
        HAL_UART_Receive_IT(&huart3, &rxByte, 1);
    }
}

const int stackSize = 512;
const int taskPriority = 2;

void createUartConsoleTask(void) {
    uartMutexHandle = xSemaphoreCreateMutexStatic(&uartMutexBuffer);
    uartConsoleRxStart();

    xTaskCreate(uartConsoleTask, "UART Console", stackSize, NULL, taskPriority, NULL);
}