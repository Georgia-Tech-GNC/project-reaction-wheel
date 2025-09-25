#include "supervisor.hpp"
#include "utils/time.hpp"
#include <mpu_wrappers.h>
#include <iostream>
#include <cstdlib>
#include <portmacro.h>

long nextLoopTimestamp = 0;

void loop(*std::vector<MessageBufferHandle_t> buffersToWatch) {
  TaskHandle_t controlTask = xTaskGetHandle("control"), imuTask = xTaskGetHandle("imu");

  TickType_t xLastWakeTime;
  const TickType_t xFrequency = 10;

  xLastWakeTime = xTaskGetTickCount();

  char receivedStr[sizeof(long long)];
  char* endChar;

  while(true) {
    bool allTasksActive = true;
    long long now = getMs();
    for (auto task : *buffersToWatch) {
      xMessageBufferReceive(task, receivedStr, sizeof(receivedStr), 10);

      long long time = strtoll(receivedStr, &endChar, 10);

      if (now - time < 50) {
        allTasksActive = false;
        break;
      }
    }

    if (allTasksActive) {
      std::cout << "Supervisor alive\n";
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void createSupervisorTask(*std::vector<MessageBufferHandle_t> buffersToWatch) {
  xTaskCreate(
    loop,
    "supervisor",
    50,
    buffersToWatch,
    1,
    nullptr
  );
}