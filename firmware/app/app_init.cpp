#include "app_init.hpp"
#include "app_mode.hpp"

#include "platform/stm32h7/flight_sensor_config.hpp"
#include "tasks/flight/flight_tasks.hpp"
#include "tasks/test/test_tasks.hpp"

void createApplicationTasks(void) {
#if APP_MODE == APP_MODE_NORMAL
    platform::stm32h7::initFlightSensorPins();

    TaskHandle_t supervisor = createSupervisorTask();
    createControlTask(supervisor);
    createImuTask(supervisor);
    createBaroTask(supervisor);

#elif APP_MODE == APP_MODE_DRIVER_TEST_BMP390
    createDriverTestBaroTask();

#elif APP_MODE == APP_MODE_DRIVER_TEST_BNO085
    createDriverTestImuTask();

#elif APP_MODE == APP_MODE_DRIVER_TEST_VESC_TELEMETRY
    createDriverTestVescTelemetryTask();

#elif APP_MODE == APP_MODE_DRIVER_TEST_VESC_CURRENT
    createDriverTestVescCurrentTask();

#elif APP_MODE == APP_MODE_BAREMETAL_UART_TEST
    // No RTOS tasks for this mode.
    // The bare-metal UART test is run directly from main.c before kernel startup.

#else
#   error "Invalid APP_MODE"
#endif
}
