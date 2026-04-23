#include "flight_data.hpp"

#include "FreeRTOS.h"
#include "semphr.h"

namespace {

RocketState g_flightData{};
SemaphoreHandle_t g_flightDataMutex{nullptr};

bool lockFlightData() {
    configASSERT(g_flightDataMutex != nullptr);

    const BaseType_t ok = xSemaphoreTake(g_flightDataMutex, portMAX_DELAY);
    return ok == pdTRUE;
}

void unlockFlightData() {
    configASSERT(g_flightDataMutex != nullptr);

    (void)xSemaphoreGive(g_flightDataMutex);
}

} // namespace

bool flightDataInit() {
    if (g_flightDataMutex == nullptr) {
        g_flightDataMutex = xSemaphoreCreateMutex();
        if (g_flightDataMutex == nullptr) {
            return false;
        }
    }

    if (!lockFlightData()) {
        return false;
    }

    g_flightData = RocketState{};
    unlockFlightData();
    return true;
}

bool flightDataReadSnapshot(RocketState& out) {
    if (!lockFlightData()) {
        return false;
    }

    out = g_flightData;
    unlockFlightData();
    return true;
}

bool flightDataSetFlightState(FlightState state) {
    if (!lockFlightData()) {
        return false;
    }

    g_flightData.flightState = state;
    unlockFlightData();
    return true;
}

bool flightDataUpdateImu(float rollRateRadS,
                         float rollDeg,
                         float pitchDeg,
                         float yawDeg,
                         uint32_t updateUs) {
    if (!lockFlightData()) {
        return false;
    }

    g_flightData.rollRateRadS = rollRateRadS;
    g_flightData.rollDeg = rollDeg;
    g_flightData.pitchDeg = pitchDeg;
    g_flightData.yawDeg = yawDeg;
    g_flightData.lastImuUpdateUs = updateUs;
    unlockFlightData();
    return true;
}

bool flightDataUpdateBaro(float pressurePa,
                          float temperatureC,
                          float altitudeM,
                          float maxAltitudeM,
                          uint32_t updateUs) {
    if (!lockFlightData()) {
        return false;
    }

    g_flightData.pressurePa = pressurePa;
    g_flightData.temperatureC = temperatureC;
    g_flightData.altitudeM = altitudeM;
    g_flightData.maxAltitudeM = maxAltitudeM;
    g_flightData.lastBaroUpdateUs = updateUs;
    unlockFlightData();
    return true;
}

bool flightDataUpdateControl(float tauCmdNm,
                             float tauMaxPrevNm,
                             float motorCurrentCmdA,
                             float busVoltageV,
                             float wheelSpeedRadS,
                             uint32_t controlDtUs,
                             uint32_t controlStartUs) {
    if (!lockFlightData()) {
        return false;
    }

    g_flightData.tauCmdNm = tauCmdNm;
    g_flightData.tauMaxPrevNm = tauMaxPrevNm;
    g_flightData.motorCurrentCmdA = motorCurrentCmdA;
    g_flightData.busVoltageV = busVoltageV;
    g_flightData.wheelSpeedRadS = wheelSpeedRadS;
    g_flightData.controlDtUs = controlDtUs;
    g_flightData.lastControlStartUs = controlStartUs;
    unlockFlightData();
    return true;
}
