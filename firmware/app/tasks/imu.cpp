#include "imy.hpp"
#include <mpu_wrappers.h>
#include <iostream>

long nextLoopTimestamp = 0;

void loop() {
  while (nextLoopTimestamp < xTaskGetTickCount()) {
    nextLoopTimestamp += 5 / PDMS_TICKS_TO_MS;
  }
  std::cout << "Roll rate: 1.0\n";
  vTaskDelayUntil(nextLoopTimestamp);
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