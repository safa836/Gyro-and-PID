#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

struct PidGains{
    float kp;
    float ki;
    float kd;
};

class PidController{
    public:
        PidController(const PidGains &gains,float minOutput, float maxOutput,float maxIntegral);

        void SetGains(const PidGains &gains);
        void SetSetpoint(float setpointDeg);
        void SetOutputLimits(float minOutput, float maxOutput);
        float Compute(float measuredDeg, float dtSec);
        void Reset();
        
        PidGains GetGains() const;
        float GetSetpoint() const;


    private:
        PidGains gains_;
        float setpointDeg_;
        float integral_;

        float maxOutput_;
        float minOutput_;
        float maxIntegral_;

        float prevMeasurementDeg_;
        bool hasPrevMeasurement_;
};



#endif //PID_CONTROLLER_H