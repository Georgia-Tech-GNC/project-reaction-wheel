#pragma once

#include <cstdint>

#include "FlightState.hpp"

struct RocketState {
    FlightState flightState{FlightState::Idle};

    float rollRateRadS{0.0f};
    float rollDeg{0.0f};
    float pitchDeg{0.0f};
    float yawDeg{0.0f};
    uint32_t lastImuUpdateUs{0};

    float pressurePa{0.0f};
    float temperatureC{0.0f};
    float altitudeM{0.0f};
    float maxAltitudeM{0.0f};
    uint32_t lastBaroUpdateUs{0};

    float tauMaxPrevNm{0.0f};
    float busVoltageV{0.0f};
    float wheelSpeedRadS{0.0f};
    float tauCmdNm{0.0f};
    float motorCurrentCmdA{0.0f};
    uint32_t controlDtUs{0};
    uint32_t lastControlStartUs{0};
};
