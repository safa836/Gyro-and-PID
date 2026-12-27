#include "Ledc.h"
#include <Arduino.h>

namespace {
    uint32_t ComputePeriodUs(uint32_t freqHz) {
    return (freqHz > 0U) ? (1000000UL / freqHz) : 20000UL;  // 50 Hz fallback
    }

    uint32_t ComputeMaxDuty(uint8_t resBits) {
    const uint8_t safeBits = (resBits < 31U) ? resBits : 31U;
    return (1UL << safeBits) - 1UL;
}
}  // namespace

Ledc::Ledc(uint8_t pin, uint32_t freqHz, uint8_t resBits,
       uint32_t minPulseUs, uint32_t maxPulseUs)
       :pin_(pin),
        freqHz_(freqHz),
        resBits_(resBits),
        periodUs_(ComputePeriodUs(freqHz)),
        maxDuty_(ComputeMaxDuty(resBits)),
        minPulseUs_(minPulseUs),
        maxPulseUs_(maxPulseUs),
        lastPulseUs_(minPulseUs),
        armed_(false) {}
bool Ledc::Init(){
    if (!ledcAttach(pin_,freqHz_,resBits_)){
        return false;
    }
    armed_ = false;
    ledcWrite(pin_, PulseToDuty(minPulseUs_));
    lastPulseUs_ = minPulseUs_;
    return true;
}
void Ledc::SetArmed(bool armed){
    armed_ = armed;
    if(!armed_){
        lastPulseUs_ = minPulseUs_;
        ledcWrite(pin_, PulseToDuty(minPulseUs_));
    }
}
bool Ledc::IsArmed() const {
  return armed_;
}
bool Ledc::WritePulseUs(uint32_t pulseUs){
    if (!armed_) {
    lastPulseUs_ = minPulseUs_;
    ledcWrite(pin_, PulseToDuty(minPulseUs_));
    return false;
    }

    if (pulseUs < minPulseUs_) {
        pulseUs = minPulseUs_;
    } else if (pulseUs > maxPulseUs_) {
        pulseUs = maxPulseUs_;
    }

    lastPulseUs_ = pulseUs;
    return WriteDuty(PulseToDuty(pulseUs));    
}
bool Ledc::WriteDuty(uint32_t duty){
    if (!armed_) {
        lastPulseUs_ = minPulseUs_;
        ledcWrite(pin_, PulseToDuty(minPulseUs_));
        return false;
    }
    if (duty > maxDuty_) {
    duty = maxDuty_;
    }
    if (maxDuty_ > 0U) {
    lastPulseUs_ = static_cast<uint32_t>(
        (static_cast<uint64_t>(duty) * periodUs_) / maxDuty_);
    }
    ledcWrite(pin_, duty);
    return true;
}
uint32_t Ledc::GetLastPulseUs() const{
    return lastPulseUs_;
}


uint32_t Ledc::PulseToDuty(uint32_t pulseUs) const{
    if (periodUs_ == 0U) {
        return 0U;
    }
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(pulseUs) * maxDuty_) / periodUs_);
}
