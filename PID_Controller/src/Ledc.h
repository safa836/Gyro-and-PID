#ifndef LEDC_H
#define LEDC_H

#include <stdint.h>



class Ledc{
    public:
        static constexpr uint32_t kDefaultFreqHz = 50U;
        static constexpr uint8_t kDefaultResBits = 16U;
        static constexpr uint32_t kDefaultMinPulseUs = 1000U;
        static constexpr uint32_t kDefaultMaxPulseUs = 2000U;

        explicit Ledc(uint8_t pin,
            uint32_t freqHz = kDefaultFreqHz,
            uint8_t resBits = kDefaultResBits,
            uint32_t minPulseUs = kDefaultMinPulseUs,
            uint32_t maxPulseUs = kDefaultMaxPulseUs);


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