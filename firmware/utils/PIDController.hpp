#ifndef PID_HPP
#define PID_HPP

class PIDController {
    
    private:
        float kP;
        float kI;
        float kD;
        float min_u;
        float max_u;
        float p;
        float i;
        float d;
        float unclamped;
        float clamped;
        bool saturated_high;
        bool saturated_low;
        float prevError;
        float integTerm;
    
    public:
        PIDController(float kP, float kI, float kD);
        PIDController(float kP, float kI, float kD, float min_u, float max_u);
        float getkP() const;
        void setkP(float newkP);
        float getkI() const;
        void setkI(float newkI);
        float getkD() const;
        void setkD(float newkD);
        void setMinClamp(float newMinClamp);
        float getMinClamp() const;
        void setMaxClamp(float newMaxClamp);
        float getMaxClamp() const;
        void reset();
        void setGains(float newkP, float newkI, float newkD);
        float compute(float error, float dt_s);

};

#endif