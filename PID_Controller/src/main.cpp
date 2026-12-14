#include <Arduino.h>
#include "Imu.h"


// #include "PidController.h"
// #include "Ledc.h"
// #include "WifiControl.h"

namespace {

constexpr uint32_t kSerialBaudRate = 115200;
constexpr uint32_t kLoopPeriodUs = 10000;  // 100 Hz (10 ms) target loop period
constexpr uint16_t kBiasCalibrationSamples = 500U;

constexpr uint8_t kMpuAddress = 0x68U;
constexpr int32_t kI2cSdaPin = 21;
constexpr int32_t kI2cSclPin = 22;

constexpr float accelScaleLsbPerG; //will be declared later
constexpr float gyroScaleLsbPerDegPerSec;
constexpr float processAngleVar;
constexpr float processBiasVar;
constexpr float measureVar; 

// Imu gImu(...);
// PidController gPid(...);
// Ledc gLedc(...);
// WifiControl gWifi(...);

uint32_t gLastLoopUs = 0;
bool gSystemReady = false;

void LogImuSample(/* passing sample type here */) {
  // TODO: Print/stream raw + filtered IMU values for logging / Python graph
}

}  // namespace

void setup() {
  // TODO: Start Serial and wait briefly if needed

  // TODO: Initialize IMU and run stationary bias calibration

  // TODO: Set gSystemReady based on whether IMU setup succeeded

  // TODO: Capture initial timestamp into gLastLoopUs
}

void loop() {
  // TODO: Enforce fixed loop cadence using micros() and kLoopPeriodUs

  // TODO: Compute dtSec and update/read IMU sample when not gSystemReady or once ready

  // TODO: Log raw and processed IMU data

  // TODO: Call StepControl(...) once PID and LEDC modules are added
}