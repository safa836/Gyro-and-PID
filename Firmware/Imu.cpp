#include "Imu.h"

#include <stdio.h>

#include <Arduino.h>
#include <SimpleKalmanFilter.h>
#include <Wire.h>

namespace {

constexpr uint8_t kRegPowerMgmt1 = 0x6BU;
constexpr uint8_t kRegAccelXoutH = 0x3BU;
constexpr uint8_t kWakeValue = 0x00U;
constexpr uint8_t kSkipBytesCount = 8U;
constexpr uint8_t kReadByteCount = 10U;
constexpr uint32_t kCalibrationDelayMs = 5U;
constexpr float kGyroScaleLsbPerDps = 131.0f;

SimpleKalmanFilter *gGyroFilter = nullptr;

}  // namespace

Imu::Imu(uint8_t address, int32_t sdaPin, int32_t sclPin,
         float measErrorDps, float estErrorDps, float processNoise)
    : address_(address),
      sdaPin_(sdaPin),
      sclPin_(sclPin),
      measErrorDps_(measErrorDps),
      estErrorDps_(estErrorDps),
      processNoise_(processNoise),
      gyroBiasDps_(0.0f),
      calibrated_(false) {
}

bool Imu::Init() {
  Wire.begin(sdaPin_, sclPin_);
  const bool wokeUp = WriteRegister(kRegPowerMgmt1, kWakeValue);

#ifdef Debug
  if (!wokeUp) {
    Serial.println("IMU wake-up failed");
  }
#endif

  if (!wokeUp) {
    return false;
  }

  if (gGyroFilter != nullptr) {
    delete gGyroFilter;
    gGyroFilter = nullptr;
  }

  gGyroFilter = new SimpleKalmanFilter(measErrorDps_, estErrorDps_, processNoise_);
  return (gGyroFilter != nullptr);
}

bool Imu::CalibrateBias(uint16_t sampleCount) {
  if (sampleCount == 0U) {
    return false;
  }

  double sumDps = 0.0;
  uint16_t validSamples = 0U;

  for (uint16_t i = 0U; i < sampleCount; i++) {
    int16_t rawGyroX = 0;
    if (ReadRawGyroX(rawGyroX)) {
      sumDps += static_cast<double>(rawGyroX) / static_cast<double>(kGyroScaleLsbPerDps);
      validSamples++;
    }
    delay(kCalibrationDelayMs);
  }

  if (validSamples == 0U) {
    calibrated_ = false;
    return false;
  }

  gyroBiasDps_ = static_cast<float>(sumDps / static_cast<double>(validSamples));
  calibrated_ = true;
  return true;
}

bool Imu::ReadGyroRate(GyroSample &sample) {
  int16_t rawGyroX = 0;
  const bool readOk = ReadRawGyroX(rawGyroX);

#ifdef Debug
  if (!readOk) {
    Serial.println("IMU gyro read failed");
  }
#endif

  if (!readOk || gGyroFilter == nullptr) {
    return false;
  }

  const float rateDps = (static_cast<float>(rawGyroX) / kGyroScaleLsbPerDps) - gyroBiasDps_;
  const float filteredDps = gGyroFilter->updateEstimate(rateDps);

  sample.rawRateDps = rateDps;
  sample.filteredRateDps = filteredDps;
  sample.timestampMs = millis();
  return true;
}

bool Imu::IsCalibrated() const {
  return calibrated_;
}

size_t Imu::FormatPlotLine(const GyroSample &sample, char *buffer, size_t bufferSize) const {
  if (buffer == nullptr || bufferSize == 0U) {
    return 0U;
  }

  const int written = snprintf(
      buffer,
      bufferSize,
      "RawGyroRate:%.2f\tFilteredRate:%.2f\n",
      static_cast<double>(sample.rawRateDps),
      static_cast<double>(sample.filteredRateDps));

  if (written < 0) {
    buffer[0] = '\0';
    return 0U;
  }

  const size_t writtenSize = static_cast<size_t>(written);
  if (writtenSize >= bufferSize) {
    buffer[bufferSize - 1U] = '\0';
    return bufferSize - 1U;
  }

  return writtenSize;
}

bool Imu::WriteRegister(uint8_t regAddr, uint8_t value) {
  Wire.beginTransmission(address_);
  Wire.write(regAddr);
  Wire.write(value);
  return (Wire.endTransmission(true) == 0U);
}

bool Imu::ReadRawGyroX(int16_t &rawGyroX) {
  Wire.beginTransmission(address_);
  Wire.write(kRegAccelXoutH);
  if (Wire.endTransmission(false) != 0U) {
    return false;
  }

  const uint8_t received = Wire.requestFrom(address_, kReadByteCount, static_cast<uint8_t>(true));
  if (received != kReadByteCount) {
    return false;
  }

  for (uint8_t i = 0U; i < kSkipBytesCount; i++) {
    (void)Wire.read();
  }

  const uint8_t highByte = static_cast<uint8_t>(Wire.read());
  const uint8_t lowByte = static_cast<uint8_t>(Wire.read());
  rawGyroX = static_cast<int16_t>((static_cast<uint16_t>(highByte) << 8U) | static_cast<uint16_t>(lowByte));
  return true;
}
