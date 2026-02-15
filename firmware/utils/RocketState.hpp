#pragma once

#include <cstdint>
#include "FlightState.hpp"

struct RocketState {
    uint32_t time_us;         
    FlightState state;        
    float rollAngle;    
    float rollRate;     
    float altitude;     
    bool vescArmed;
    float wheelSpeed;
    float currentCmd;
};