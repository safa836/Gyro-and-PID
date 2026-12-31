#include <Arduino.h>

namespace {

constexpr uint32_t kSerialBaud = 115200;

// Match your testbench pins and 50 Hz ESC timing (from your main.cpp notes)[cite: 2]
constexpr uint8_t kMotorLeftPin = 18U;
constexpr uint8_t kMotorRightPin = 19U;
constexpr uint32_t kPwmFreqHz = 50U;
constexpr uint8_t kPwmResBits = 16U;

constexpr uint32_t kMinPulseUs = 1000U;
constexpr uint32_t kMaxPulseUs = 2000U;

// Sweep settings for finding breakaway / stall floor
constexpr uint32_t kSweepStartUs = 1000U;
constexpr uint32_t kSweepEndUs = 1600U;
constexpr uint32_t kSweepStepUs = 10U;
constexpr uint32_t kSweepStepMs = 400U;

uint32_t PulseUsToDuty(uint32_t pulseUs) {
  const uint32_t periodUs = 1000000UL / kPwmFreqHz;  // 20000 us at 50 Hz
  const uint32_t maxDuty = (1UL << kPwmResBits) - 1U;
  return static_cast<uint32_t>(
      (static_cast<uint64_t>(pulseUs) * maxDuty) / periodUs);
}

void AttachMotorPwm(uint8_t pin) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(pin, kPwmFreqHz, kPwmResBits);
#else
  static uint8_t nextChannel = 0;
  const uint8_t ch = nextChannel++;
  ledcSetup(ch, kPwmFreqHz, kPwmResBits);
  ledcAttachPin(pin, ch);
#endif
}

void WriteBothPulsesUs(uint32_t pulseUs) {
  if (pulseUs < kMinPulseUs) pulseUs = kMinPulseUs;
  if (pulseUs > kMaxPulseUs) pulseUs = kMaxPulseUs;

  const uint32_t duty = PulseUsToDuty(pulseUs);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(kMotorLeftPin, duty);
  ledcWrite(kMotorRightPin, duty);
#else
  ledcWrite(0, duty);
  ledcWrite(1, duty);
#endif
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

void RunEndpointCalibration() {
  Serial.println("\n--- ESC ENDPOINT CALIBRATION (PROPS OFF) ---");
  Serial.println("1. Make sure ESC battery is DISCONNECTED.");
  WriteBothPulsesUs(kMaxPulseUs);
  Serial.printf("Outputting MAX throttle (%lu us).\n", static_cast<unsigned long>(kMaxPulseUs));
  WaitForEnter("2. Connect ESC battery, wait for calibration beeps, then press ENTER.");

  WriteBothPulsesUs(kMinPulseUs);
  Serial.printf("Outputting MIN throttle (%lu us) to save endpoints.\n",
                static_cast<unsigned long>(kMinPulseUs));
  delay(2500);

  Serial.println("Endpoint calibration complete. Motors held at MIN throttle.");
}

void RunBreakawaySweep() {
  Serial.println("\n--- BREAKAWAY / FLOOR SWEEP ---");
  Serial.println("Watch/listen for each motor to start spinning, then note the pulse.");
  WriteBothPulsesUs(kMinPulseUs);
  delay(1000);

  for (uint32_t us = kSweepStartUs; us <= kSweepEndUs; us += kSweepStepUs) {
    WriteBothPulsesUs(us);
    Serial.printf("pulse_us=%lu\n", static_cast<unsigned long>(us));

    const uint32_t startMs = millis();
    while ((millis() - startMs) < kSweepStepMs) {
      if (Serial.available() > 0 && Serial.read() == 'x') {
        WriteBothPulsesUs(kMinPulseUs);
        Serial.println("Sweep aborted -> MIN throttle.");
        return;
      }
      delay(10);
    }
  }

  WriteBothPulsesUs(kMinPulseUs);
  Serial.println("Sweep finished -> MIN throttle.");
}

void PrintMenu() {
  Serial.println("\n=== Independent ESC Calibration Tool ===");
  Serial.println("  c : Run endpoint calibration (2000 us -> 1000 us)");
  Serial.println("  s : Run breakaway sweep (send 'x' to abort)");
  Serial.println("  m : Safe disarm / MIN throttle (1000 us)");
}

}  // namespace

void setup() {
  Serial.begin(kSerialBaud);
  delay(500);

  AttachMotorPwm(kMotorLeftPin);
  AttachMotorPwm(kMotorRightPin);
  WriteBothPulsesUs(kMinPulseUs);

  PrintMenu();
}

void loop() {
  if (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());
    if (cmd == 'c' || cmd == 'C') {
      RunEndpointCalibration();
      PrintMenu();
    } else if (cmd == 's' || cmd == 'S') {
      RunBreakawaySweep();
      PrintMenu();
    } else if (cmd == 'm' || cmd == 'M') {
      WriteBothPulsesUs(kMinPulseUs);
      Serial.println("Forced MIN throttle (1000 us).");
    }
  }
}