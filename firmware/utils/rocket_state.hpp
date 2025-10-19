#ifndef ROCKET_STATE_H
#define ROCKET_STATE_H

struct RocketState {
    double time;         
    double state;        
    double rollAngle;    
    double rollRate;     
    double altitude;     
    double actuatorOutput;
};

#endif