#include <Arduino.h>

constexpr uint8_t  ESC_PIN      = 18;
constexpr uint32_t PWM_FREQ_HZ  = 50;      // 50 Hz = 20,000 us period
constexpr uint8_t  PWM_RES_BITS = 16;      // 16-bit = 0..65535 counts
constexpr uint32_t PWM_MAX_DUTY = 65535;
constexpr uint32_t PERIOD_US    = 20000;

constexpr int MIN_PULSE_US = 1000;         // 0% throttle
constexpr int MAX_PULSE_US = 2000;         // 100% throttle

int currentPulseUs = MIN_PULSE_US;

void writeEscMicrosec(int pulse_US){
  pulse_US = constrain(pulse_US,MIN_PULSE_US,MAX_PULSE_US);
  uint32_t duty = (static_cast<uint64_t>(pulse_US) * PWM_MAX_DUTY) / PERIOD_US;
  ledcWrite(ESC_PIN,duty);
  }

void setup(){
  Serial.begin(115200);
  delay(500);
  ledcAttach(ESC_PIN,PWM_FREQ_HZ,PWM_RES_BITS);

  writeEscMicrosec(MIN_PULSE_US);

  Serial.println("ESC Controller Ready.");
  Serial.println("Type a pulse width between 1000 and 2000 (us) and press Enter.");
}
void loop(){
  if (Serial.available()>0){
    int requestedUS = Serial.parseInt();

    if (requestedUS >= MIN_PULSE_US && requestedUS <= MAX_PULSE_US){
      currentPulseUs = requestedUS;

      writeEscMicrosec(currentPulseUs);

      Serial.print("Throttle set to: ");
      Serial.print(currentPulseUs);
      Serial.println(" us");
      
      }
    while (Serial.available() > 0) {
      Serial.read();
    }
    }
  
  }
