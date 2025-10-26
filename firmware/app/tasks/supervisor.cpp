#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdlib>
#include <stdio.h>
#include <vector>
#include <cstdint>
#include <inttypes.h>
#include "message_buffer.h"
#include "FreeRTOS.h"

constexpr TickType_t period = frequencyToTickPeriod(10);

constexpr TickType_t bufferReceiveTimeoutTicks = pdMS_TO_TICKS(10);

static void supervisorTask (void* pvParameters) {
  auto* buffersToWatch = static_cast<std::vector<MessageBufferHandle_t>*>(pvParameters);
  TaskHandle_t controlTask = xTaskGetHandle("control"), imuTask = xTaskGetHandle("imu");

  TickType_t lastWakeTime = xTaskGetTickCount();

  char receivedStr[32];
  char* endChar;

  int iteration = 0;

  while(true) {
    iteration++;

    bool allTasksActive = true;
    uint64_t now = getMs();
    for (auto task : *buffersToWatch) {
      size_t bytesRead = xMessageBufferReceive(task, receivedStr, sizeof(receivedStr), bufferReceiveTimeoutTicks);
      if (bytesRead == 0) {
        allTasksActive = false;
        break;
      }

      long long time = strtoll(receivedStr, &endChar, 10);

      if (now - time > 50) {
        allTasksActive = false;
        break;
      }
    }

    if (allTasksActive && iteration == 10) {
      iteration = 0;
      std::printf("Supervisor alive.\n");
    }

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 1;

void createSupervisorTask(std::vector<MessageBufferHandle_t>* buffersToWatch) {
  xTaskCreate(
    supervisorTask,
    "supervisor",
    stackSize,
    buffersToWatch,
    priority,
    nullptr
  );
}