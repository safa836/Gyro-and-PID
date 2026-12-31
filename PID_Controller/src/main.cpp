#include <Arduino.h>
#include "Imu.h"
#include "PidController.h"
#include "Ledc.h"
#include "WifiControl.h"

namespace {

constexpr uint32_t kSerialBaudRate = 115200;
constexpr uint32_t kLoopPeriodUs = 10000;  // 100 Hz (10 ms) target loop period
constexpr uint16_t kBiasCalibrationSamples = 500U;

constexpr uint8_t kMpuAddress = 0x68U;
constexpr int32_t kI2cSdaPin = 21;
constexpr int32_t kI2cSclPin = 22;

constexpr float accelScaleLsbPerG = 16384.0f; //real values will be on the test bench declared later
constexpr float gyroScaleLsbPerDegPerSec = 131.0f;
constexpr float processAngleVar = 1e-4f;
constexpr float processBiasVar= 1e-5f;
float measureVar = 0.3f; 

ImuConfig gImuConfig = {
    .i2cAddress = kMpuAddress,
    .sdaPin = kI2cSdaPin,
    .sclPin = kI2cSclPin,
    .accelScaleLsbPerG = accelScaleLsbPerG,
    .gyroScaleLsbPerDegPerSec = gyroScaleLsbPerDegPerSec,
    .processAngleVar = processAngleVar,
    .processBiasVar = processBiasVar,
    .measureVar = measureVar
};

constexpr PidGains kInitialPidGains = {1.0f,0.0f,0.0f};
constexpr float kPidMinOutput = -100.0f;
constexpr float kPidMaxOutput = 100.0f;
constexpr float kPidMaxIntegral = 50.0f;

constexpr uint8_t kMotorCount = 4U;

constexpr uint8_t kMotorPins[kMotorCount] = {
    18U,  // Front-Left (Left side)
    19U,  // Front-Right (Right side)
    23U,  // Rear-Left (Left side)
    4U,  // Rear-Right (Right side)
};

// +1.0f = base + pidOutput (Left side), -1.0f = base - pidOutput (Right side)
constexpr float kAxisMixSign[kMotorCount] = {
    +1.0f,
    -1.0f,
    +1.0f,
    -1.0f,
};

constexpr uint32_t kPwmFreqHz = 50U;
constexpr uint8_t kPwmResBits = 16U;
constexpr uint32_t kMinPulseUs = 1000U;
constexpr uint32_t kMaxPulseUs = 2000U;
constexpr uint32_t kArmedIdlePulseUs = 1400U; //exact value will be updated soon


Imu gImu(gImuConfig);

PidController gPid(kInitialPidGains,kPidMinOutput,kPidMaxOutput,kPidMaxIntegral);

Ledc gMotors[kMotorCount] = {
    Ledc(kMotorPins[0], kPwmFreqHz, kPwmResBits, kMinPulseUs, kMaxPulseUs),
    Ledc(kMotorPins[1], kPwmFreqHz, kPwmResBits, kMinPulseUs, kMaxPulseUs),
    Ledc(kMotorPins[2], kPwmFreqHz, kPwmResBits, kMinPulseUs, kMaxPulseUs),
    Ledc(kMotorPins[3], kPwmFreqHz, kPwmResBits, kMinPulseUs, kMaxPulseUs),
};

WifiConfig gWifiConfig{};
WifiControl gWifi(gWifiConfig);

uint32_t gLastLoopUs = 0;
bool gMotorsReady = false;
bool gSystemReady = false;
float gSetpointDeg = 0.0f;
float gLastPidOutput = 0.0f;
bool gMotorsArmed = false;
uint32_t gLastMotorPulseUs[kMotorCount] = {
    kMinPulseUs, kMinPulseUs, kMinPulseUs, kMinPulseUs,
};

void LogImuSample(const ImuSample &sample) {
  static uint32_t lastLogMs = 0;
  constexpr uint32_t kLogIntervalMs = 20;

  const uint32_t nowMs = millis();
  if ((nowMs - lastLogMs) < kLogIntervalMs) {
    return;
  }
  lastLogMs = nowMs;

  char line[128];
const int written = snprintf(
      line,
      sizeof(line),
      "RawAccelDeg:%.2f\tFilteredDeg:%.2f\tGyroDps:%.2f\tP:%.1f\tM:%lu,%lu,%lu,%lu\n",
      static_cast<double>(sample.rawAccelDeg),
      static_cast<double>(sample.filteredAngleDeg),
      static_cast<double>(sample.calibratedGyroDps),
      static_cast<double>(gLastPidOutput),
      static_cast<unsigned long>(gLastMotorPulseUs[0]),
      static_cast<unsigned long>(gLastMotorPulseUs[1]),
      static_cast<unsigned long>(gLastMotorPulseUs[2]),
      static_cast<unsigned long>(gLastMotorPulseUs[3]));

  if (written > 0) {
    Serial.print(line);
  }
}

}  // namespace
uint32_t ClampPulseUs(float pulseUs){
  if (pulseUs < static_cast<float>(kMinPulseUs)){
    return kMinPulseUs;
  }
  if (pulseUs > static_cast<float>(kMaxPulseUs)){
    return kMaxPulseUs;
  }
  return static_cast<uint32_t>(pulseUs + 0.5f);
}

void SetMotorsArmed(bool armed) {
  const bool canArm = armed && gSystemReady && gMotorsReady;
  gMotorsArmed = canArm;

  if (!canArm) {
    gPid.Reset();
    gLastPidOutput = 0.0f;
  }

  for (uint8_t i = 0; i < kMotorCount; ++i) {
    gMotors[i].SetArmed(canArm);
    const uint32_t targetUs = canArm ? kArmedIdlePulseUs : kMinPulseUs;
    gLastMotorPulseUs[i] = targetUs;
    gMotors[i].WritePulseUs(targetUs);
  }
}

void ApplyMotorMix(float pidOutput) {
  if (!gSystemReady || !gMotorsReady || !gMotorsArmed) {
    for (uint8_t i = 0; i < kMotorCount; ++i) {
      gLastMotorPulseUs[i] = kMinPulseUs;
      gMotors[i].WritePulseUs(kMinPulseUs);
    }
    return;
  }

  const float base = static_cast<float>(kArmedIdlePulseUs);
  for (uint8_t i = 0; i < kMotorCount; ++i) {
    const uint32_t pulseUs = ClampPulseUs(base + (kAxisMixSign[i] * pidOutput));
    gLastMotorPulseUs[i] = pulseUs;
    gMotors[i].WritePulseUs(pulseUs);
  }
}

void PollSerialCommands() {
  while (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());
    if (cmd == 'a' || cmd == 'A') {
      if (gSystemReady && gMotorsReady) {
        SetMotorsArmed(true);
        Serial.println("ARMED");
      } else {
        Serial.println("ARM_REJECTED");
      }
    } else if (cmd == 'd' || cmd == 'D' || cmd == ' ') {
      SetMotorsArmed(false);
      Serial.println("DISARMED");
    }
  }
}
void PollWifiCommands() {
  PidGains newGains{};
  if (gWifi.ConsumeGains(newGains)) {
    gPid.SetGains(newGains);
    Serial.printf("Gains updated: Kp=%.3f Ki=%.3f Kd=%.3f\n",
                  newGains.kp, newGains.ki, newGains.kd);
  }

  float newSetpoint = 0.0f;
  if (gWifi.ConsumeSetpoint(newSetpoint)) {
    gSetpointDeg = newSetpoint;
    gPid.SetSetpoint(gSetpointDeg);
    Serial.printf("Setpoint updated: %.2f deg\n", gSetpointDeg);
  }

  bool requestedArm = false;
  if (gWifi.ConsumeArmRequest(requestedArm)) {
    if (requestedArm && gSystemReady && gMotorsReady) {
      SetMotorsArmed(true);
      Serial.println("ARMED (WiFi)");
    } else if (!requestedArm) {
      SetMotorsArmed(false);
      Serial.println("DISARMED (WiFi)");
    } else {
      Serial.println("ARM_REJECTED (WiFi)");
    }
  }
}
void StepControl(const ImuSample &sample, float dtSec) {

  if (!gMotorsArmed) {
    gLastPidOutput = 0.0f;
    ApplyMotorMix(0.0f);
    return;
  }

  const float pidOutput = gPid.Compute(sample.filteredAngleDeg, dtSec);
  gLastPidOutput = pidOutput;

  ApplyMotorMix(pidOutput);
}

void setup() {
  Serial.begin(kSerialBaudRate);
  delay(500);
  
  Serial.println("PID_Controller logging started");
  Serial.println("Format: RawAccelDeg:<deg>\tFilteredDeg:<deg>\tGyroDps:<deg/s>\tP:<out>\tM:<p0,p1,p2,p3>");
  //the Python logger can tell logging has started.

  bool motorsOk = true;
  for (uint8_t i = 0; i < kMotorCount; ++i) {
    if (!gMotors[i].Init()) {
      Serial.printf("Motor %u PWM initialization failed.\n", i);
      motorsOk = false;
    }
  }
  gMotorsReady = motorsOk;
  SetMotorsArmed(false);

  bool imuCalibrated = false;
  if (gImu.Init()) {
    Serial.println("IMU initialized successfully.");
    Serial.println("Keep the sensor stationary for bias calibration...");
    delay(2000);

    if (gImu.CalibrateBias(kBiasCalibrationSamples)) {
      Serial.println("Bias calibration completed successfully.");
      imuCalibrated = true;
    } else {
      Serial.println("Bias calibration failed.");
    }
  } else {
    Serial.println("IMU initialization failed.");
  }

  gSystemReady = imuCalibrated && gMotorsReady;
  if (gWifi.Begin()) {
    char ip[20];
    gWifi.CopyIpAddress(ip, sizeof(ip));
    Serial.print("WiFi ready. Open http://");
    Serial.println(ip);
  } else {
    Serial.println("WiFi initialization failed.");
  }
  gLastLoopUs = micros();
}


void loop() {
  PollSerialCommands();
  gWifi.Poll();
  PollWifiCommands();
  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = nowUs - gLastLoopUs;
  if (elapsedUs < kLoopPeriodUs) {
    return;
  }
  gLastLoopUs = nowUs;
  const float rawDtSec = static_cast<float>(elapsedUs)* 1e-6f;
  const float dtSec = (rawDtSec <= 0.0f || rawDtSec>0.1f) ? 0.01f : rawDtSec;

  ImuSample sample{};
  const bool readOk = gImu.Read(dtSec, sample);

  if (readOk) {
    LogImuSample(sample);

    WifiTelemetry tel{};
    tel.timestampMs = sample.timestampMs;
    tel.rawAccelDeg = sample.rawAccelDeg;
    tel.filteredAngleDeg = sample.filteredAngleDeg;
    tel.gyroDps = sample.calibratedGyroDps;
    tel.setpointDeg = gSetpointDeg;
    tel.pidOutput = gLastPidOutput;
    for (uint8_t i = 0; i < WifiTelemetry::kMotorCount; ++i) {
      tel.motorPulseUs[i] = gLastMotorPulseUs[i];
    }
    tel.armed = gMotorsArmed;
    gWifi.SendTelemetry(tel);
  }

  if (gSystemReady && readOk) {
    StepControl(sample, dtSec);
  }

}