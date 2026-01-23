#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdio>
#include "drivers/BNO085.hpp"

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 2;
constexpr TickType_t mutexTimeout = 25;

class Dev {
  public:
    bool transfer(const uint8_t* tx, uint8_t* rx,std::size_t len) {
      return true;
    }

    void delay_ms(uint32_t ms) {

    }
};

struct Irq {
    constexpr bool data_ready() const { return false; }
    constexpr void latch_from_isr() {}
    constexpr void clear_latch() {}
};

Dev dev;
drivers::BNO085<Dev, Irq> imu(dev);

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
  xTaskCreate(
    imuTask,
    "imu",
    stackSize,
    static_cast<void*>(&params),
    priority,
    &imuTaskHandle
  );
}