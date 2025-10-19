#ifndef ROCKET_STATE_H
#define ROCKET_STATE_H

#include <cstdint>
#include "flight_state.hpp"

struct RocketState {
    uint32_t time_us;         
    FlightState state;        
    float rollAngle;    
    float rollRate;     
    float altitude;     
    float actuatorOutput;
};

#endif