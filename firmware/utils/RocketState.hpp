#pragma once

#include <cstdint>

#include "FlightState.hpp"
#include "Quaternion.hpp"
#include "Vector3.hpp"

struct RocketState {
    FlightState flightState{FlightState::Idle};

    float rollRateRadS{0.0f};
    Quaternion attitude{};
    Vector3 accelMps2{};
    uint32_t lastImuUpdateUs{0};

    float pressurePa{0.0f};
    float temperatureC{0.0f};
    float altitudeM{0.0f};
    uint32_t lastBaroUpdateUs{0};

    float tauMaxPrevNm{0.0f};
    float busVoltageV{0.0f};
    float wheelSpeedRadS{0.0f};
    float tauCmdNm{0.0f};
    float motorCurrentCmdA{0.0f};
    uint32_t controlDtUs{0};
};
