#include "tasks.hpp"
#include "utils/time.hpp"
#include "utils/RocketState.hpp"
#include "drivers/BMP390.hpp"
#include "drivers/spi_concepts.hpp"
#include <cstddef>
#include <cstdint>
#include <cstdio>

constexpr TickType_t period = frequencyToTickPeriod(100);
constexpr drivers::BMP390_OVERSAMPLING TEMP_OSR = drivers::BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x1;
constexpr drivers::BMP390_OVERSAMPLING PRESS_OSR = drivers::BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x1;
constexpr drivers::BMP390_IIR_COEFFICIENTS IIR = drivers::BMP390_IIR_COEFFICIENTS::BMP390_IIR_COEFFICIENTS_0; 
constexpr drivers::BMP390_ODR ODR = drivers::BMP390_ODR::BMP390_ODR_200Hz;

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 2;

class DummyDev {
    public: 
        bool transfer(const uint8_t* tx, uint8_t* rx, std::size_t len) {
            return true;
        }
        void delay_ms(uint32_t ms) {
        }
};

DummyDev dev; 
drivers::BMP390<DummyDev> baro(dev);

static void bmp390Task(void* pvParameters) {
    TickType_t lastWakeTime = xTaskGetTickCount();
    auto baroParams = static_cast<BaroTaskParams*>(pvParameters);
    auto supervisorHandle = baroParams->supervisorHandle;
    auto rocketStateMutex = baroParams->rocketStateMutex;
    auto rocketState = baroParams->rocketState;
    baro.initialize(TEMP_OSR, PRESS_OSR, IIR, ODR);

    // Wait for first valid sample before entering periodic loop (guard cached getters / first write).
    float p, t;
    while (!baro.has_sample()) {
        baro.read(p, t);
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    while (true) {
        bool okBaroRead = baro.read(p, t);
        if (okBaroRead) {
            if (xSemaphoreTake(rocketStateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                rocketState->temp = t;
                rocketState->pressure = p;
                xSemaphoreGive(rocketStateMutex);
            }
        }
        vTaskDelayUntil(&lastWakeTime, period);
    }
}



void createBmp390Task(BaroTaskParams* params) {
    xTaskCreate(
        bmp390Task,
        "bmp390",
        stackSize,
        static_cast<void*>(params),
        priority,
        nullptr
    );
}