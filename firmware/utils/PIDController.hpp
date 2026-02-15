#ifndef PIDController_HPP
#define PIDController_HPP

class PIDController {
    
    private:
        float kP, kI, kD;
        float min_u, max_u;                 // output clamp
        float min_integral, max_integral;   // integral clamp
        float prevError;
        float integTerm;
    
    public:
        PIDController(float kP, float kI, float kD);
        PIDController(float kP, float kI, float kD, float min_u, float max_u);
        PIDController(float kP, float kI, float kD,
              float min_u, float max_u,
              float min_integral, float max_integral);
        float getkP() const;
        void setkP(float newkP);
        float getkI() const;
        void setkI(float newkI);
        float getkD() const;
        void setkD(float newkD);
        void setMinOutClamp(float newMinClamp);
        float getMinOutClamp() const;
        void setMaxOutClamp(float newMaxClamp);
        float getMaxOutClamp() const;
        void setMinIntegralClamp(float newMinClamp);
        float getMinIntegralClamp() const;
        void setMaxIntegralClamp(float newMaxClamp);
        float getMaxIntegralClamp() const;
        void reset();
        void setGains(float newkP, float newkI, float newkD);
        float compute(float error, float dt_s);

};

#endif // PIDController_HPP