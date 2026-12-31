#include <Arduino.h>

namespace {

constexpr uint32_t kSerialBaud = 115200U;

constexpr uint8_t kMotorCount = 4U;
constexpr uint8_t kMotorPins[kMotorCount] = {
    18U,  // Motor 0
    19U,  // Motor 1
    23U,  // Motor 2
    4U,   // Motor 3
};

constexpr uint32_t kPwmFreqHz = 50U;
constexpr uint8_t kPwmResBits = 16U;

constexpr uint32_t kMinPulseUs = 1000U;
constexpr uint32_t kMaxPulseUs = 2000U;

constexpr uint32_t kSweepStartUs = 1000U;
constexpr uint32_t kSweepEndUs = 1600U;
constexpr uint32_t kSweepStepUs = 10U;
constexpr uint32_t kSweepStepMs = 400U;

uint32_t ClampPulseUs(uint32_t pulseUs) {
  if (pulseUs < kMinPulseUs) return kMinPulseUs;
  if (pulseUs > kMaxPulseUs) return kMaxPulseUs;
  return pulseUs;
}

uint32_t PulseUsToDuty(uint32_t pulseUs) {
  const uint32_t periodUs = 1000000UL / kPwmFreqHz;  // 20000 us at 50 Hz
  const uint32_t maxDuty = (1UL << kPwmResBits) - 1U;
  return static_cast<uint32_t>(
      (static_cast<uint64_t>(pulseUs) * maxDuty) / periodUs);
}

bool AttachMotorPwm(uint8_t index, uint8_t pin) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)index;
  return ledcAttach(pin, kPwmFreqHz, kPwmResBits);
#else
  if (index >= 16U) return false;
  const double actualFreq = ledcSetup(index, kPwmFreqHz, kPwmResBits);
  if (actualFreq <= 0.0) return false;
  ledcAttachPin(pin, index);
  return true;
#endif
}

void WriteMotorPulseUs(uint8_t index, uint32_t pulseUs) {
  if (index >= kMotorCount) return;
  const uint32_t duty = PulseUsToDuty(ClampPulseUs(pulseUs));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(kMotorPins[index], duty);
#else
  ledcWrite(index, duty);
#endif
}

void WriteAllPulsesUs(uint32_t pulseUs) {
  for (uint8_t i = 0; i < kMotorCount; ++i) {
    WriteMotorPulseUs(i, pulseUs);
  }
}

void WaitForEnter(const char* prompt) {
  Serial.println(prompt);
  while (Serial.available() > 0) {
    Serial.read();
  }
  while (true) {
    if (Serial.available() > 0) {
      const char c = static_cast<char>(Serial.read());
      if (c == '\n' || c == '\r') {
        break;
      }
    }
    delay(10);
  }
}

void RunEndpointCalibrationAll4() {
  Serial.println("\n--- 4-MOTOR ESC ENDPOINT CALIBRATION (PROPS OFF) ---");
  Serial.println("1. Make sure ESC battery is DISCONNECTED.");
  WriteAllPulsesUs(kMaxPulseUs);
  Serial.printf("Outputting MAX throttle (%lu us) on all 4 pins.\n",
                static_cast<unsigned long>(kMaxPulseUs));
  WaitForEnter("2. Connect ESC battery, wait for calibration beeps, then press ENTER.");

  WriteAllPulsesUs(kMinPulseUs);
  Serial.printf("Outputting MIN throttle (%lu us) on all 4 pins to save endpoints.\n",
                static_cast<unsigned long>(kMinPulseUs));
  delay(2500);
  Serial.println("Endpoint calibration complete. All 4 held at MIN throttle.");
}

void RunSweep(int8_t motorIndex) {
  const bool allMotors = (motorIndex < 0);
  Serial.println("\n--- BREAKAWAY / FLOOR SWEEP ---");
  if (allMotors) {
    Serial.println("Sweeping ALL 4 motors together. Send 'x' to abort.");
  } else {
    Serial.printf("Sweeping Motor %d (GPIO %u) only. Send 'x' to abort.\n",
                  motorIndex, kMotorPins[motorIndex]);
  }

  WriteAllPulsesUs(kMinPulseUs);
  delay(1000);

  for (uint32_t us = kSweepStartUs; us <= kSweepEndUs; us += kSweepStepUs) {
    if (allMotors) {
      WriteAllPulsesUs(us);
    } else {
      WriteAllPulsesUs(kMinPulseUs);
      WriteMotorPulseUs(static_cast<uint8_t>(motorIndex), us);
    }
    Serial.printf("pulse_us=%lu\n", static_cast<unsigned long>(us));

    const uint32_t startMs = millis();
    while ((millis() - startMs) < kSweepStepMs) {
      if (Serial.available() > 0 && Serial.read() == 'x') {
        WriteAllPulsesUs(kMinPulseUs);
        Serial.println("Sweep aborted -> MIN throttle on all 4 motors.");
        return;
      }
      delay(10);
    }
  }

  WriteAllPulsesUs(kMinPulseUs);
  Serial.println("Sweep finished -> MIN throttle on all 4 motors.");
}

void PrintMenu() {
  Serial.println("\n=== 4-Motor ESC Calibration Tool (GPIO 18, 19, 23, 4) ===");
  Serial.println("  c       : Endpoint calibration on all 4 motors (2000 -> 1000 us)");
  Serial.println("  s       : Breakaway sweep on all 4 motors (send 'x' to abort)");
  Serial.println("  0/1/2/3 : Breakaway sweep on one motor at a time");
  Serial.println("  m       : Safe disarm / MIN throttle on all 4 (1000 us)");
}

}  // namespace

void setup() {
  Serial.begin(kSerialBaud);
  delay(500);

  bool allOk = true;
  for (uint8_t i = 0; i < kMotorCount; ++i) {
    const bool ok = AttachMotorPwm(i, kMotorPins[i]);
    Serial.printf("Motor %u (GPIO %u) PWM init: %s\n",i, kMotorPins[i], ok ? "OK" : "FAIL");
    allOk = allOk && ok;
  }

  WriteAllPulsesUs(kMinPulseUs);
  if (!allOk) {
    Serial.println("WARNING: One or more PWM channels failed to attach.");
  }
  PrintMenu();
}

void loop() {
  if (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());
    if (cmd == 'c' || cmd == 'C') {
      RunEndpointCalibrationAll4();
      PrintMenu();
    } else if (cmd == 's' || cmd == 'S') {
      RunSweep(-1);
      PrintMenu();
    } else if (cmd >= '0' && cmd <= '3') {
      RunSweep(static_cast<int8_t>(cmd - '0'));
      PrintMenu();
    } else if (cmd == 'm' || cmd == 'M') {
      WriteAllPulsesUs(kMinPulseUs);
      Serial.println("Forced MIN throttle (1000 us) on all 4 motors.");
    }
  }
}