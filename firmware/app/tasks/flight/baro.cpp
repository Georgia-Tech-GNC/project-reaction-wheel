#include "flight_tasks.hpp"

#include "flight_data.hpp"
#include "preflight.hpp"
#include "state_machine.hpp"
#include "utils/BaroAltitudeEstimator.hpp"
#include "utils/FlightState.hpp"
#include "utils/config.hpp"
#include "utils/time.hpp"

#include "drivers/BMP390.hpp"
#include "main.h"
#include "platform/stm32h7/config.hpp"
#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"

namespace {

using drivers::BMP390;
using drivers::BMP390_IIR_COEFFICIENTS;
using drivers::BMP390_ODR;
using drivers::BMP390_OVERSAMPLING;
using platform::stm32h7::SpiTransferDev;

constexpr TickType_t kInitRetryDelay =
    pdMS_TO_TICKS(cfg::task::sensorInitRetryMs);
constexpr uint32_t kIdleInitPublishIntervalLoops = 10u;

bool initializeBaro(BMP390<SpiTransferDev>& baro) {
    return baro.initialize(
        BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x2,
        BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x8,
        BMP390_IIR_COEFFICIENTS::BMP390_IIR_COEFFICIENTS_3,
        BMP390_ODR::BMP390_ODR_100Hz
    );
}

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

    bool baroInitialized = false;
    uint32_t idleInitPublishCounter = 0u;
    TickType_t lastInitAttempt = xTaskGetTickCount() - kInitRetryDelay;
    TickType_t lastWakeTime = xTaskGetTickCount();

    while (true) {
        const TickType_t nowTicks = xTaskGetTickCount();

        FlightState flightState{};
        if (!flightDataGetFlightState(flightState)) {
            vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_BARO_PERIOD);
            continue;
        }

        if (flightState == FlightState::Idle) {
            if (!baroInitialized && ((nowTicks - lastInitAttempt) >= kInitRetryDelay)) {
                baroInitialized = initializeBaro(baro);
                preflightSetBaroSensorInitialized(baroInitialized);
                idleInitPublishCounter = 0u;
                lastInitAttempt = nowTicks;
            }

            if (baroInitialized) {
                if (idleInitPublishCounter == 0u) {
                    preflightSetBaroSensorInitialized(true);
                }
                idleInitPublishCounter =
                    (idleInitPublishCounter + 1u) % kIdleInitPublishIntervalLoops;
            }

            if (baroInitialized && baro.sample() && baro.has_sample()) {
                const float pressurePa = baro.pressure_pa();
                const float temperatureC = baro.temperature_c();
                const uint32_t updateUs = highResolutionTimeUs();

                bool shouldBeginTare = false;
                if (estimatorInitialized &&
                    preflightTryBeginBaroTare(shouldBeginTare) &&
                    shouldBeginTare) {
                    altitudeEstimator.beginTare();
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
                        updateUs
                    );
                } else {
                    flightDataUpdateBaro(
                        pressurePa,
                        temperatureC,
                        0.0f,
                        updateUs
                    );
                }
            }
        } else {
            if (baro.sample() && baro.has_sample()) {
                const float pressurePa = baro.pressure_pa();
                const float temperatureC = baro.temperature_c();
                const uint32_t updateUs = highResolutionTimeUs();

                float altitudeM = 0.0f;
                if (altitudeEstimator.processSample(pressurePa, altitudeM) &&
                    flightDataUpdateBaro(
                        pressurePa,
                        temperatureC,
                        altitudeM,
                        updateUs
                    ) &&
                    updateFlightStateFromBaro(altitudeM)) {
                    xTaskNotify(supervisorHandle, SPR_NOTIFY_BARO_BIT, eSetBits);
                }
            }
        }
        vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_BARO_PERIOD);
    }
}

} // namespace

void createBaroTask(TaskHandle_t supervisorHandle) {
    xTaskCreate(
        baroTask,
        "baro",
        cfg::task::baroStackWords,
        static_cast<void*>(supervisorHandle),
        cfg::task::baroPriority,
        nullptr
    );
}
