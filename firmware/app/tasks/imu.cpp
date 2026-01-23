#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdio>
#include "drivers/BNO085.hpp"

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 2;
constexpr TickType_t mutexTimeout = 25;
constexpr uint16_t imuIntPin = 1;

TaskHandle_t imuTaskHandle;

class Dev {
  public:
    bool transfer(const uint8_t* tx, uint8_t* rx,std::size_t len) {
      return true;
    }

    void delay_ms(uint32_t ms) {

    }
};

Dev dev;
drivers::BNO085<Dev> imu(dev);

static void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin != imuIntPin)
    return;

  BaseType_t hpw = pdFALSE;
  vTaskNotifyGiveFromISR(imuTaskHandle, &hpw);
  portYIELD_FROM_ISR(hpw);
}

static void imuTask(void* pvParameters) {
  ImuTaskParams* params = static_cast<ImuTaskParams*>(pvParameters);

  auto supervisorHandle = params->supervisorHandle;
  auto rocketStateMutex = params->rocketStateMutex;
  auto rocketState = params->rocketState;

  while (true) {
    // Wait for notification
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    imu.service();

    // Read Z gyro as angular velocity (rad/s)
    drivers::BNO085_Vec3 gyroOut;
    imu.readGyro(gyroOut);

    drivers::BNO085_EulerDeg eulerOut;
    imu.readEulerDeg(eulerOut);

    xSemaphoreTake(rocketStateMutex, mutexTimeout);

    rocketState->rollRate = gyroOut.z;
    rocketState->rollAngle = eulerOut.roll;

    xSemaphoreGive(rocketStateMutex);

    // Heartbeat pulse: set IMU bit in supervisor's notification value.
    xTaskNotify(supervisorHandle, SUPERVISOR_NOTIFY_IMU_BIT, eSetBits);
  }
}

void createImuTask(ImuTaskParams params) {
  imu.initialize({
    100
  });

  xTaskCreate(
    imuTask,
    "imu",
    stackSize,
    static_cast<void*>(&params),
    priority,
    &imuTaskHandle
  );
}