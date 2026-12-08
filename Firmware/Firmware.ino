//will be completed later


#include <Arduino.h>

#include "Imu.h"

namespace {

constexpr uint32_t kSerialBaudRate = 115200U;
constexpr uint8_t kMpuAddress = 0x68U;
constexpr int32_t kI2cSdaPin = 21;
constexpr int32_t kI2cSclPin = 22;
constexpr uint16_t kCalibrationSamples = 300U;
constexpr uint32_t kSampleIntervalMs = 10U;
constexpr size_t kPlotBufferSize = 64U;

constexpr float kDefaultMeasErrorDps = 0.5f;
constexpr float kDefaultEstErrorDps = 0.5f;
constexpr float kDefaultProcessNoise = 0.01f;

Imu gImu(kMpuAddress, kI2cSdaPin, kI2cSclPin,
         kDefaultMeasErrorDps, kDefaultEstErrorDps, kDefaultProcessNoise);
uint32_t gLastSampleMs = 0U;

}

void setup() {
  Serial.begin(kSerialBaudRate);

  if (gImu.Init()) {
    (void)gImu.CalibrateBias(kCalibrationSamples);
  }

  gLastSampleMs = millis();
}

void loop() {
  const uint32_t nowMs = millis();
  if (nowMs - gLastSampleMs < kSampleIntervalMs) {
    return;
  }
  gLastSampleMs = nowMs;

  GyroSample sample{};
  if (gImu.ReadGyroRate(sample)) {
    char plotBuffer[kPlotBufferSize] = {};
    const size_t length = gImu.FormatPlotLine(sample, plotBuffer, sizeof(plotBuffer));
    if (length > 0U) {
      Serial.write(reinterpret_cast<const uint8_t *>(plotBuffer), length);
    }
  }
}
