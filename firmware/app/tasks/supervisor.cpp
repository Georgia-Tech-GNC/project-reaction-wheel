#include "supervisor.hpp"
#include "utils/time.hpp"
#include <mpu_wrappers.h>
#include <iostream>
#include <cstdlib>
#include <portmacro.h>
#include <stdio.h>

long nextLoopTimestamp = 0;
const uint32_t frequency = 10;
const TickType_t period = TICK_RATE_HZ / frequency;

static void supervisorTask (void* pvParameters) {
  MessageBufferHandle_t = buffersToWatch = static_cast<MessageBufferHandle_t>(pvParameters);
  TaskHandle_t controlTask = xTaskGetHandle("control"), imuTask = xTaskGetHandle("imu");

  TickType_t lastWakeTime;

  lastWakeTime = xTaskGetTickCount();

  char receivedStr[32];
  char* endChar;

  while(true) {
    bool allTasksActive = true;
    uint64_t now = static_cast<uint64_t>getMs();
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

    vTaskDelayUntil(&lastWakeTime, xFrequency);
  }
}

void createSupervisorTask(std::vector<MessageBufferHandle_t>* buffersToWatch) {
  xTaskCreate(
    loop,
    "supervisor",
    256,
    buffersToWatch,
    1,
    nullptr
  );
}