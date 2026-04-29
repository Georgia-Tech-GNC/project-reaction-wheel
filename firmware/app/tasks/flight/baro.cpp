#include "flight_tasks.hpp"

#include "flight_data.hpp"
#include "preflight.hpp"
#include "utils/BaroAltitudeEstimator.hpp"
#include "utils/FlightState.hpp"
#include "utils/time.hpp"

#include "drivers/BMP390.hpp"
#include "main.h"
#include "platform/stm32h7/flight_sensor_config.hpp"
#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"

namespace {

using drivers::BMP390;
using drivers::BMP390_IIR_COEFFICIENTS;
using drivers::BMP390_ODR;
using drivers::BMP390_OVERSAMPLING;
using platform::stm32h7::SpiTransferDev;

constexpr TickType_t kInitRetryDelay = pdMS_TO_TICKS(1000);

constexpr uint32_t kStackWords = 2048;
constexpr UBaseType_t kPriority = 2;

void baroTask(void* pvParameters) {
    auto supervisorHandle = static_cast<TaskHandle_t>(pvParameters);

    SpiTransferDev spi({
        .hspi = platform::stm32h7::flightBaroSpi(),
        .cs_port = platform::stm32h7::flightBaroCsPort(),
        .cs_pin = platform::stm32h7::flightBaroCsPin(),
        .spi_timeout_ms = 100,
    });

    BMP390<SpiTransferDev> baro(spi);
    BaroAltitudeEstimator altitudeEstimator;
    const bool estimatorInitialized = altitudeEstimator.initialize();

    bool baroInitialized = baro.initialize(
        BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x2,
        BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x8,
        BMP390_IIR_COEFFICIENTS::BMP390_IIR_COEFFICIENTS_3,
        BMP390_ODR::BMP390_ODR_12p5Hz
    );
    float maxAltitudeM = 0.0f;
    TickType_t lastInitAttempt = xTaskGetTickCount();
    TickType_t lastWakeTime = xTaskGetTickCount();

    while (true) {
        const TickType_t nowTicks = xTaskGetTickCount();

        if (!baroInitialized && ((nowTicks - lastInitAttempt) >= kInitRetryDelay)) {
            baroInitialized = baro.initialize(
                BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x2,
                BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x8,
                BMP390_IIR_COEFFICIENTS::BMP390_IIR_COEFFICIENTS_3,
                BMP390_ODR::BMP390_ODR_12p5Hz
            );
            lastInitAttempt = nowTicks;

            if (!baroInitialized) {
                vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_BARO_PERIOD);
                continue;
            }
        }

        FlightState flightState{};
        if (!flightDataGetFlightState(flightState)) {
            vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_BARO_PERIOD);
            continue;
        }

        if (flightState == FlightState::Idle) {
            if (baroInitialized && baro.sample() && baro.has_sample()) {
                const float pressurePa = baro.pressure_pa();
                const float temperatureC = baro.temperature_c();
                const uint32_t updateUs = highResolutionTimeUs();

                bool shouldBeginTare = false;
                if (estimatorInitialized &&
                    preflightTryBeginBaroTare(shouldBeginTare) &&
                    shouldBeginTare) {
                    altitudeEstimator.beginTare();
                    maxAltitudeM = 0.0f;
                }

                if (estimatorInitialized && altitudeEstimator.tareInProgress()) {
                    if (altitudeEstimator.addTareSample(pressurePa) &&
                        altitudeEstimator.isTareComplete()) {
                        preflightCompleteBaroTare();
                    }
                }

                float altitudeM = 0.0f;
                if (estimatorInitialized &&
                    altitudeEstimator.isTareComplete() &&
                    altitudeEstimator.processSample(pressurePa, altitudeM)) {
                    flightDataUpdateBaro(
                        pressurePa,
                        temperatureC,
                        altitudeM,
                        maxAltitudeM,
                        updateUs
                    );
                } else {
                    flightDataUpdateBaro(
                        pressurePa,
                        temperatureC,
                        0.0f,
                        maxAltitudeM,
                        updateUs
                    );
                }
            }
        } else {
            // Flight-mode barometer sampling and altitude publication will go here.
            xTaskNotify(supervisorHandle, SPR_NOTIFY_BARO_BIT, eSetBits);
        }
        vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_BARO_PERIOD);
    }
}

} // namespace

void createBaroTask(TaskHandle_t supervisorHandle) {
    xTaskCreate(
        baroTask,
        "baro",
        kStackWords,
        static_cast<void*>(supervisorHandle),
        kPriority,
        nullptr
    );
}
