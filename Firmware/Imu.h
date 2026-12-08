#ifndef FW_IMU_H
#define FW_IMU_H

#include <stddef.h>
#include <stdint.h>

struct GyroSample {
  float rawRateDps;
  float filteredRateDps;
  uint32_t timestampMs;
};

class Imu {
public:
  Imu(uint8_t address, int32_t sdaPin, int32_t sclPin,
      float measErrorDps, float estErrorDps, float processNoise);

  bool Init();
  bool CalibrateBias(uint16_t sampleCount);
  bool ReadGyroRate(GyroSample &sample);
  bool IsCalibrated() const;
  size_t FormatPlotLine(const GyroSample &sample, char *buffer, size_t bufferSize) const;

private:
  bool WriteRegister(uint8_t regAddr, uint8_t value);
  bool ReadRawGyroX(int16_t &rawGyroX);

  uint8_t address_;
  int32_t sdaPin_;
  int32_t sclPin_;
  float measErrorDps_;
  float estErrorDps_;
  float processNoise_;
  float gyroBiasDps_;
  bool calibrated_;
};

#endif  // FW_IMU_H
