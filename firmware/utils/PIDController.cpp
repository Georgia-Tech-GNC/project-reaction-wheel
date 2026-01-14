#include "PIDController.hpp"
#include <algorithm>

PIDController::PIDController(float kp, float ki, float kd) 
    : PIDController(kp, ki, kd, -1.0f, 1.0f) {
}

PIDController::PIDController(float kp, float ki, float kd, float min_u, float max_u)
    : kP{kp}, kI{ki}, kD{kd}, min_u{min_u}, max_u{max_u}, integTerm{0}, prevError{0} {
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

void PIDController::setGains(float newkP, float newkI, float newkD) {
    kP = newkP;
    kI = newkI;
    kD = newkD;
}

void PIDController::setMinClamp(float newMinClamp) {
    min_u = newMinClamp;
}

void PIDController::setMaxClamp(float newMaxClamp) {
    max_u = newMaxClamp;
}

void PIDController::reset() {
    integTerm = 0;
    prevError = 0;
}

float PIDController::compute(float error, float dt_s) {

    float newIntegTerm = integTerm + error * dt_s;

    float P = kP * error;
    float I = kI * newIntegTerm;
    float D = 0.0f;
    
    // prevents /0 error
    if (dt_s > 0.0f) {
        D = kD * ((error - prevError) / dt_s);
    }

    float unclamped = P + I + D;
    float clamped = std::clamp(unclamped, min_u, max_u);

    bool saturated_high = (unclamped > max_u) && (error > 0);
    bool saturated_low  = (unclamped < min_u) && (error < 0);

    // only update the integral accumulator if the control
    // output is not saturated
    if (!saturated_high && !saturated_low) {
        integTerm = newIntegTerm;
    }

    prevError = error;

    return clamped;
}


