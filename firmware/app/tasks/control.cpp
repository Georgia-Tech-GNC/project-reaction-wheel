#include "control.hpp"
#include <mpu_wrappers.h>
#include <iostream>

long nextLoopTimestamp = 0;

void loop() {
  while (nextLoopTimestamp < xTaskGetTickCount()) {
    nextLoopTimestamp += 10 / PDMS_TICKS_TO_MS;
  }
  std::cout << "Control loop tick\n";
  vTaskDelayUntil(nextLoopTimestamp);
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