#include "flight_data.hpp"

#include "FreeRTOS.h"
#include "semphr.h"

namespace {

RocketState g_flightData{};
SemaphoreHandle_t g_flightDataMutex{nullptr};

} // namespace

bool flightDataInit() {
    if (g_flightDataMutex == nullptr) {
        g_flightDataMutex = xSemaphoreCreateMutex();
        if (g_flightDataMutex == nullptr) {
            return false;
        }
    }

    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData = RocketState{};
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataReadSnapshot(RocketState& out) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    out = g_flightData;
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataSetFlightState(FlightState state) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.flightState = state;
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataGetFlightState(FlightState& state) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    state = g_flightData.flightState;
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataUpdateImu(float rollRateRadS,
                         float rollDeg,
                         float pitchDeg,
                         float yawDeg,
                         uint32_t updateUs) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.rollRateRadS = rollRateRadS;
    g_flightData.rollDeg = rollDeg;
    g_flightData.pitchDeg = pitchDeg;
    g_flightData.yawDeg = yawDeg;
    g_flightData.lastImuUpdateUs = updateUs;
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataUpdateBaro(float pressurePa,
                          float temperatureC,
                          float altitudeM,
                          float maxAltitudeM,
                          uint32_t updateUs) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.pressurePa = pressurePa;
    g_flightData.temperatureC = temperatureC;
    g_flightData.altitudeM = altitudeM;
    g_flightData.maxAltitudeM = maxAltitudeM;
    g_flightData.lastBaroUpdateUs = updateUs;
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataUpdateControl(float tauCmdNm,
                             float tauMaxPrevNm,
                             float motorCurrentCmdA,
                             float busVoltageV,
                             float wheelSpeedRadS,
                             uint32_t controlDtUs,
                             uint32_t controlStartUs) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.tauCmdNm = tauCmdNm;
    g_flightData.tauMaxPrevNm = tauMaxPrevNm;
    g_flightData.motorCurrentCmdA = motorCurrentCmdA;
    g_flightData.busVoltageV = busVoltageV;
    g_flightData.wheelSpeedRadS = wheelSpeedRadS;
    g_flightData.controlDtUs = controlDtUs;
    g_flightData.lastControlStartUs = controlStartUs;
    xSemaphoreGive(g_flightDataMutex);
    return true;
}
