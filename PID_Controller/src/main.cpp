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

constexpr uint8_t kMotorLeftPin = 18U;
constexpr uint8_t kMotorRightPin = 19U;
constexpr uint32_t kPwmFreqHz = 50U;
constexpr uint8_t kPwmResBits = 16U;
constexpr uint32_t kMinPulseUs = 1000U;
constexpr uint32_t kMaxPulseUs = 2000U;
constexpr uint32_t kArmedIdlePulseUs = 1400U; //exact value will be updated soon


Imu gImu(gImuConfig);

PidController gPid(kInitialPidGains,kPidMinOutput,kPidMaxOutput,kPidMaxIntegral);

Ledc gMotorLeft(kMotorLeftPin,kPwmFreqHz,kPwmResBits,kMinPulseUs,kMaxPulseUs);
Ledc gMotorRight(kMotorRightPin,kPwmFreqHz,kPwmResBits,kMinPulseUs,kMaxPulseUs);
WifiConfig gWifiConfig{};
WifiControl gWifi(gWifiConfig);

uint32_t gLastLoopUs = 0;
bool gSystemReady = false;
float gSetpointDeg = 0.0f;
float gLastPidOutput = 0.0f;
bool gMotorsArmed = false;
uint32_t gLastLeftPulseUs = kMinPulseUs;
uint32_t gLastRightPulseUs = kMinPulseUs;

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
      "RawAccelDeg:%.2f\tFilteredDeg:%.2f\tGyroDps:%.2f\n",
      static_cast<double>(sample.rawAccelDeg),
      static_cast<double>(sample.filteredAngleDeg),
      static_cast<double>(sample.calibratedGyroDps));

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

void SetMotorsArmed(bool armed){
  gMotorsArmed = armed;
  gMotorLeft.SetArmed(armed);
  gMotorRight.SetArmed(armed);

  if(!armed){
    gPid.Reset();
    gLastPidOutput = 0.0f;
    gLastLeftPulseUs = kMinPulseUs;
    gLastRightPulseUs = kMinPulseUs;
    gMotorLeft.WritePulseUs(kMinPulseUs);
    gMotorRight.WritePulseUs(kMinPulseUs);

  }
}

void ApplyMotorMix(float pidOutput){

  if (!gSystemReady || !gMotorsArmed) {
    gMotorLeft.WritePulseUs(kMinPulseUs);
    gMotorRight.WritePulseUs(kMinPulseUs);
    return;
  }
  const float base = static_cast<float>(kArmedIdlePulseUs);
  const uint32_t leftUs = ClampPulseUs(base + pidOutput);
  const uint32_t rightUs = ClampPulseUs(base - pidOutput);
  gMotorLeft.WritePulseUs(leftUs);
  gMotorRight.WritePulseUs(rightUs);
}

void PollSerialCommands(){
  while(Serial.available()>0){
    const char cmd = static_cast<char>(Serial.read());
    if (cmd == 'a' || cmd == 'A') {
      if(gSystemReady){
        SetMotorsArmed(true);
        Serial.println("ARMED");
      }
    }
    if(cmd == 'd'|| cmd == 'D' || cmd== ' '){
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
    if (requestedArm && gSystemReady) {
      SetMotorsArmed(true);
      Serial.println("ARMED (WiFi)");
    } else if (!requestedArm) {
      SetMotorsArmed(false);
      Serial.println("DISARMED (WiFi)");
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

void LogTelemetry(const ImuSample &sample, float pidOutput){
}


void setup() {
  Serial.begin(kSerialBaudRate);
  delay(500);
  
  Serial.println("PID_Controller logging started");
  Serial.println("Format: RawAccelDeg:<deg>\tFilteredDeg:<deg>\tGyroDps:<deg/s>");
  //the Python logger can tell logging has started.

  bool leftOk = gMotorLeft.Init();
  bool rightOk = gMotorRight.Init();
  if(!leftOk){
    Serial.println("Motor Left PWM initialization failed.");
  }
  if(!rightOk){
    Serial.println("Motor Right PWM initialization failed.");
  }


  SetMotorsArmed(false);
  if(gImu.Init()){
    Serial.println("IMU initialized successfully.");
    Serial.println("Keep the sensor stationary for bias calibration...");
    delay(2000); //2 seconds

    if(gImu.CalibrateBias(kBiasCalibrationSamples)){
      Serial.println("Bias calibration completed successfully.");
      gSystemReady = true;
    } else {
      Serial.println("Bias calibration failed.");
    }
  } else {
    Serial.println("IMU initialization failed.");
  }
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
    tel.leftPulseUs = gLastLeftPulseUs;
    tel.rightPulseUs = gLastRightPulseUs;
    tel.armed = gMotorsArmed;
    gWifi.SendTelemetry(tel);
  }

  if (gSystemReady && readOk) {
    StepControl(sample, dtSec);
  }

}