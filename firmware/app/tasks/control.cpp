#include "control.hpp"
#include <mpu_wrappers.h>
#include <iostream>

void loop() {
  TickType_t xLastWakeTime;
  const TickType_t xFrequency = 100;

  xLastWakeTime = xTaskGetTickCount();

  while(true) {
    std::cout << "Control loop tick\n";

    std::ostringstream oss;
    oss << getMs();
    char* str = oss.c_str();
    xMessageBufferSend(*params, str, std::strLen(str), 0);
    
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void createControlTask(MessageBufferHandle_t supervisorMessageBuffer) {
  xTaskCreate(
    loop,
    "control",
    50,
    *supervisorMessageBuffer,
    1,
    nullptr
  );
}