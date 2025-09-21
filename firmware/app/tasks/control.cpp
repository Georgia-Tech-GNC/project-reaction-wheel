#include "control.hpp"
#include <mpu_wrappers.h>
#include <iostream>

void loop() {
  TickType_t xLastWakeTime;
  const TickType_t xFrequency = 100;

  xLastWakeTime = xTaskGetTickCount();

  while(true) {
    std::cout << "Control loop tick\n";
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void createControlTask() {
  xTaskCreate(
    loop,
    "control",
    50,
    nullptr,
    1,
    nullptr
  );
}