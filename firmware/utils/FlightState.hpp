#pragma once

#include <cstdint>

enum class FlightState : uint8_t {
    IDLE = 0,
    ARMED = 1,
    ASCENT = 2,
    UNCONTROLLED_ASCENT = 3,
    CHUTE = 4,
    LANDED = 5,
    TEST = 6,
};