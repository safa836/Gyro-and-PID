#include <Wire.h>
#include <SimpleKalmanFilter.h>

static const uint8_t MPU_ADDR         = 0x68;
static const uint8_t REG_PWR_MGMT_1   = 0x6B;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;
static const float   GYRO_SCALE       = 131.0f; // ±250 °/s -> LSB/(°/s)

SimpleKalmanFilter gyroKalman(0.5f, 0.5f, 0.01f);

float gyroX_offset = 0.0f;

bool readGyroX(int16_t &gx) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;

  
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)10, (uint8_t)true) != 10) return false;
  for (uint8_t i = 0; i < 8; i++) {
    (void)Wire.read();
  }
  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

float calibrateOffset(uint16_t samples = 300) {
  double sum = 0.0;
  uint16_t count = 0;
  int16_t gx;
  for (uint16_t i = 0; i < samples; i++) {
    if (readGyroX(gx)) {
      sum += (gx / GYRO_SCALE);
      count++;
    }
    delay(5);
  }
  return (count > 0) ? (float)(sum / count) : 0.0f;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x00);
  Wire.endTransmission(true);

  delay(100);
  gyroX_offset = calibrateOffset(300);
}

void loop() {
  int16_t gx;
  if (readGyroX(gx)) {
    float rawRate = (gx / GYRO_SCALE) - gyroX_offset;
    float filteredRate = gyroKalman.updateEstimate(rawRate);

    Serial.print("RawGyroRate:");
    Serial.print(rawRate, 2);
    Serial.print("\tFilteredRate:");
    Serial.println(filteredRate, 2);
  }
  delay(10);
}
