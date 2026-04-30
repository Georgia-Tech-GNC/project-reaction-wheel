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
                         const Quaternion& attitude,
                         const Vector3& accelMps2,
                         uint32_t updateUs) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.rollRateRadS = rollRateRadS;
    g_flightData.attitude = attitude;
    g_flightData.accelMps2 = accelMps2;
    g_flightData.lastImuUpdateUs = updateUs;
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataUpdateBaro(float pressurePa,
                          float temperatureC,
                          float altitudeM,
                          uint32_t updateUs) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.pressurePa = pressurePa;
    g_flightData.temperatureC = temperatureC;
    g_flightData.altitudeM = altitudeM;
    g_flightData.lastBaroUpdateUs = updateUs;
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataUpdateControl(float tauCmdNm,
                             float tauMaxPrevNm,
                             float motorCurrentCmdA,
                             float busVoltageV,
                             float wheelSpeedRadS,
                             uint32_t controlDtUs) {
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
    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataSetFault(uint32_t faultMask, uint32_t updateUs) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.faultFlags |= faultMask;
    if (faultMask != 0u) {
        g_flightData.lastFaultTimeUs = updateUs;
    }

    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataClearFaults(uint32_t faultMask) {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.faultFlags &= ~faultMask;
    if (g_flightData.faultFlags == 0u) {
        g_flightData.lastFaultTimeUs = 0u;
    }

    xSemaphoreGive(g_flightDataMutex);
    return true;
}

bool flightDataResetFaults() {
    configASSERT(g_flightDataMutex != nullptr);

    if (xSemaphoreTake(g_flightDataMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_flightData.faultFlags = Fault_None;
    g_flightData.lastFaultTimeUs = 0u;

    xSemaphoreGive(g_flightDataMutex);
    return true;
}
