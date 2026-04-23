#pragma once

#include <cstdint>

enum class FlightState : uint8_t {
    Idle = 0,
    Armed = 1,
    Ascent = 2,
    Recovery = 3,
    NoControl = 4,
    Landed = 5,
};
