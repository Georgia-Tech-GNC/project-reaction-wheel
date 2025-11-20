#include "interrupts.h"
#include "semaphore.h"
#include "FreeRTOS.h"

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  BaseType_t woken = pdFalse;

  switch (GPIO_Pin)
  {
  case IMU_INTERRUPT_PIN:
    xSemaphoreGiveFromISR(imuDataReadySemaphore, &woken);
    portYIELD_FROM_ISR(woken);
    break;
  
  default:
    break;
  }
}