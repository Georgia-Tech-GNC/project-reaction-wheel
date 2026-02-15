#pragma once

#include <cstdint>
#include "FlightState.hpp"

struct RocketState {      
    FlightState state;        
    float rollAngle;    
    float rollRate;     
    float altitude;
    float wheelSpeed;
    float currentCmd;
    float actuatorOutput;
    bool vescArmed;
};