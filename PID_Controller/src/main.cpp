#include <Arduino.h>
#include "Imu.h"
#include "PidController.h"



// #include "Ledc.h"
// #include "WifiControl.h"

namespace {

constexpr uint32_t kSerialBaudRate = 115200;
constexpr uint32_t kLoopPeriodUs = 10000;  // 100 Hz (10 ms) target loop period
constexpr uint16_t kBiasCalibrationSamples = 500U;

constexpr uint8_t kMpuAddress = 0x68U;
constexpr int32_t kI2cSdaPin = 21;
constexpr int32_t kI2cSclPin = 22;

constexpr float accelScaleLsbPerG = 16384.0f; //real values will be on the test benhc declared later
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
Imu gImu(gImuConfig);
PidController gPid(kInitialPidGains,kPidMinOutput,kPidMaxOutput,kPidMaxIntegral);

// Ledc gLedc(...);
// WifiControl gWifi(...);

uint32_t gLastLoopUs = 0;
bool gSystemReady = false;
float gSetpointDeg = 0.0f;
float gLastPidOutput = 0.0f;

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

void setup() {
  Serial.begin(kSerialBaudRate);
  delay(500);
  
  Serial.println("PID_Controller logging started");
  Serial.println("Format: RawAccelDeg:<deg>\tFilteredDeg:<deg>\tGyroDps:<deg/s>");
  //so the Python logger can tell logging has started.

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

  gLastLoopUs = micros();
}

void loop() {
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
  }

  if (gSystemReady && readOk) {
  // TODO: Call StepControl(...) once PID and LEDC modules are added
  }

}