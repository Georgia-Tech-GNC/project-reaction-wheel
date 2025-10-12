#include "tasks.hpp"
#include "utils/time.hpp"
#include <iostream>
#include <cstdlib>
#include <portmacro.h>
#include <stdio.h>

long nextLoopTimestamp = 0;
const TickType_t period = frequencyToPeriod(10);

static void supervisorTask (void* pvParameters) {
  MessageBufferHandle_t buffersToWatch = static_cast<MessageBufferHandle_t>(pvParameters);
  TaskHandle_t controlTask = xTaskGetHandle("control"), imuTask = xTaskGetHandle("imu");

  TickType_t lastWakeTime;

  lastWakeTime = xTaskGetTickCount();

  char receivedStr[32];
  char* endChar;

  while(true) {
    bool allTasksActive = true;
    uint64_t now = getMs();
    for (auto task : *buffersToWatch) {
      size_t bytesRead = xMessageBufferReceive(task, receivedStr, sizeof(receivedStr), 10);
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

    if (allTasksActive) {
      std::printf("Supervisor alive.");
    }

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

uint stackSize = 256;
uint priority = 1;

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