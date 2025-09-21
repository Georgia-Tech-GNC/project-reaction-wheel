#include "imu.hpp"
#include <mpu_wrappers.h>
#include <iostream>

long nextLoopTimestamp = 0;

void loop() {
  TickType_t xLastWakeTime;
  const TickType_t xFrequency = 200;

  xLastWakeTime = xTaskGetTickCount();

  while(true) {
    std::cout << "Roll rate: 1.0\n";
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void createImuTask() {
  xTaskCreate(
    loop,
    "imu",
    50,
    nullptr,
    1,
    nullptr
  );
}