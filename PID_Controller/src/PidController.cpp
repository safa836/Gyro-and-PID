#include "PidController.h"

namespace
{
   float ClampFloat(float value,float minValue, float maxValue){
    if (value>maxValue){
        return maxValue;
    }
    if (value<minValue){
        return minValue;
    }
    return value;
   }
} // namespace

PidController::PidController(const PidGains &gains,float minOutput, float maxOutput,float maxIntegral)
    : gains_(gains),
      setpointDeg_(0.0f),
      integral_(0.0f),
      maxOutput_(maxOutput),
      minOutput_(minOutput),
      maxIntegral_(maxIntegral),
      prevMeasurementDeg_(0.0f),
      hasPrevMeasurement_(false)
{}
void PidController::SetGains(const PidGains &gains){
    gains_ = gains;
}
void PidController::SetSetpoint(float setpointDeg){
    setpointDeg_ = setpointDeg;
}

void PidController::SetOutputLimits(float minOutput, float maxOutput){
    if(minOutput <= maxOutput){
        minOutput_ = minOutput;
        maxOutput_ = maxOutput;
    }
}

float PidController::Compute(float measuredDeg, float dtSec){

    if(dtSec <= 0.0f || dtSec > 0.1f){
        return 0.0f;
    }
    const float error = setpointDeg_ - measuredDeg;
    const float p = gains_.kp * error;

    if (maxIntegral_<=0.0f){
        integral_ = 0.0f;
    }else{
        integral_ += error * dtSec;
        integral_ = ClampFloat(integral_, -maxIntegral_, maxIntegral_);
    }
    const float i = gains_.ki * integral_;
    float d = 0.0f;
    if(hasPrevMeasurement_){
        float derivative = -(measuredDeg - prevMeasurementDeg_) / dtSec;
        d = gains_.kd * derivative;
    }
    prevMeasurementDeg_ = measuredDeg;
    hasPrevMeasurement_ = true;


    const float rawOutput = p + i + d;
    return ClampFloat(rawOutput, minOutput_, maxOutput_);
}

void PidController::Reset(){
    integral_ = 0.0f;
    prevMeasurementDeg_ = 0.0f;
    hasPrevMeasurement_ = false;
}

PidGains PidController::GetGains() const{
    return gains_;
}

float PidController::GetSetpoint() const{
    return setpointDeg_;
}