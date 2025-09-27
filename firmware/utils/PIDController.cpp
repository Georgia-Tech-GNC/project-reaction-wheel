#include "PIDController.hpp"
#include <iostream>
#include <algorithm>

PIDController::PIDController(float kp, float ki, float kd) 
    : PIDController(kp, ki, kd, -1.0, 1.0) {
}

PIDController::PIDController(float kp, float ki, float kd, float min_u, float max_u)
    : kP{kp}, kI{ki}, kD{kd}, min_u{min_u}, max_u{max_u}, integTerm{0}, prevError{0}, p{0}, i{0}, d{0}, unclamped{0}, clamped{0}, saturated_high{false}, saturated_low{false} {
}

float PIDController::getkP() const {
    return kP;
}

float PIDController::getkI() const {
    return kI;
}

float PIDController::getkD() const {
    return kD;
}

float PIDController::getMinClamp() const {
    return min_u;
}

float PIDController::getMaxClamp() const{
    return max_u;
}


void PIDController::setkP(float newkP){
    kP = newkP;
} 

void PIDController::setkI(float newkI){
    kI = newkI;
} 

void PIDController::setkD(float newkD){
    kD = newkD;
} 

void PIDController::setMinClamp(float newMinClamp) {
    min_u = newMinClamp;
}

void PIDController::setMaxClamp(float newMaxClamp) {
    max_u = newMaxClamp;
}

void PIDController::setGains(float newkP, float newkI, float newkD) {
    kP = newkP;
    kI = newkI;
    kD = newkD;
}

void PIDController::reset() {
    integTerm = 0;
    prevError = 0;
}

float PIDController::compute(float error, float dt_s) {

    p = kP * error;
    i = kI * integTerm;
    d = kD * ((error - prevError)/dt_s);
    unclamped = p + i + d;
    clamped = std::clamp(unclamped, min_u, max_u);
    saturated_high = (unclamped > max_u) && (error > 0);
    saturated_low  = (unclamped < min_u) && (error < 0);

    if(!saturated_high && !saturated_low) {
        integTerm += error * dt_s;
    }

    prevError = error;
    return clamped;
}


