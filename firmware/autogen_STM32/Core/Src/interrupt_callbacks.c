static void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  switch (GPIO_Pin)
  {
  case IMU_INT_Pin:
    BaseType_t hpw = pdFALSE;
    vTaskNotifyGiveFromISR(imuTaskHandle, &hpw);
    portYIELD_FROM_ISR(hpw);
    break;
  
  default:
    break;
  } 
}