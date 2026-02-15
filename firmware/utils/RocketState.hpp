#pragma once

#include <cstdint>
#include "FlightState.hpp"

struct RocketState {      
    FlightState state;        
    float rollAngle;    
    float rollRate;     
    float altitude;     
    bool vescArmed;
    float wheelSpeed;
    float currentCmd;
};