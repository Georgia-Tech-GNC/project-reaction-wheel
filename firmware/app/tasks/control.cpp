#include "control.hpp"
#include <mpu_wrappers.h>
#include <iostream>

void loop() {
  std::cout << "Control loop tick\n";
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