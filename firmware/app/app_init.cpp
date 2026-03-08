#include "app_init.hpp"
#include "app_mode.hpp"

#include "tasks/flight/flight_tasks.hpp"
#include "tasks/test/test_tasks.hpp"

void createApplicationTasks(void) {
#if APP_MODE == APP_MODE_NORMAL
    TaskHandle_t supervisor = createSupervisorTask();
    createControlTask(supervisor);
    createImuTask(supervisor);

#elif APP_MODE == APP_MODE_DRIVER_TEST_BMP390
    createDriverTestBaroTask();

#elif APP_MODE == APP_MODE_DRIVER_TEST_BNO085
    createDriverTestImuTask();

#else
#   error "Invalid APP_MODE"
#endif
}