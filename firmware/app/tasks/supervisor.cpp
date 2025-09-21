#include "supervisor.hpp"
#include <mpu_wrappers.h>
#include <iostream>

long nextLoopTimestamp = 0;

void loop() {
  TickType_t xLastWakeTime;
  const TickType_t xFrequency = 100;

  xLastWakeTime = xTaskGetTickCount();

  while(true) {
    
    
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void createSupervisorTask() {
  xTaskCreate(
    loop,
    "supervisor",
    50,
    nullptr,
    1,
    nullptr
  );
}