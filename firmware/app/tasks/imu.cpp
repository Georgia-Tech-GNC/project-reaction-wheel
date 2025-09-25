#include "imu.hpp"
#include "utils/time.hpp"
#include <mpu_wrappers.h>
#include <iostream>
#include <sstream>
#include <string>

void loop(void* params) {
  TickType_t xLastWakeTime;
  const TickType_t xFrequency = 200;

  xLastWakeTime = xTaskGetTickCount();

  while(true) {
    std::cout << "Roll rate: 1.0\n";
    
    std::ostringstream oss;
    oss << getMs();
    char* str = oss.c_str();
    xMessageBufferSend(*params, str, std::strLen(str), 0);

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void createImuTask(MessageBufferHandle_t supervisorMessageBuffer) {
  xTaskCreate(
    loop,
    "imu",
    50,
    *supervisorMessageBuffer,
    1,
    nullptr
  );
}