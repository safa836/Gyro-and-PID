#ifndef LEDC_H
#define LEDC_H

#include <stdint.h>



class Ledc{
    public:
        Ledc(uint8_t pin, uint32_t freqHz = 50U, uint8_t resBits = 16U,
       uint32_t minPulseUs = 1000U, uint32_t maxPulseUs = 2000U);
        bool Init();
        void SetArmed(bool armed);
        bool IsArmed() const;

        bool WritePulseUs(uint32_t pulseUs);
        bool WriteDuty(uint32_t duty);

        uint32_t GetLastPulseUs() const;


    private:

        uint32_t PulseToDuty(uint32_t pulseUs) const;
        
        uint8_t pin_;
        uint32_t freqHz_;
        uint8_t resBits_;
        uint32_t periodUs_;
        uint32_t maxDuty_;
        uint32_t minPulseUs_;
        uint32_t maxPulseUs_;
        uint32_t lastPulseUs_;
        bool armed_;

};

#endif //LEDC_H