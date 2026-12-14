#include <Imu.h>

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

constexpr uint8_t kRegPowerMgmt1 = 0x6BU;
constexpr uint8_t kRegAccelXoutH = 0x3BU;
constexpr uint8_t kWakeValue = 0x00U;
constexpr uint8_t kBurstReadBytes = 14U;
constexpr uint32_t kCalibrationDelayMs = 5U;

    Imu::Imu(const ImuConfig &config) 
    : config_(config),
      gyroBiasDps_(0.0f),
      angleDeg_(0.0f),
      p_{{1.0f, 0.0f}, {0.0f, 1.0f}},
      calibrated_(false),
      initialized_(false) {}
    

    bool Imu::Init() {
        Wire.begin(config_.sdaPin, config_.sclPin);
        const bool wokeUp = WriteRegister(kRegPowerMgmt1, kWakeValue);
        if (!wokeUp) {
            initialized_ = false;
            return false;
        }
        int16_t gx=0, gy=0, gz=0, ax=0, ay=0, az=0;
        if (ReadRawRegisters(gx, gy, gz, ax, ay, az)) {
            const float axG = static_cast<float>(ax) / config_.accelScaleLsbPerG;
            const float ayG = static_cast<float>(ay) / config_.accelScaleLsbPerG;
            const float azG = static_cast<float>(az) / config_.accelScaleLsbPerG;
            angleDeg_ = ComputeAccelAngleDeg(axG, ayG, azG);
        }

        initialized_ = true;
        return true;
    }

    bool Imu::CalibrateBias(uint16_t sampleCount) {
        if (!initialized_ || sampleCount == 0U || config_.gyroScaleLsbPerDegPerSec <= 0.0f) {
            calibrated_ = false;
            return false;
        }
        double sumDps = 0.0;
        uint16_t validSamples = 0U;
        for (uint16_t i = 0U; i<sampleCount; i++){
            int16_t gx=0, gy=0, gz=0, ax=0, ay=0, az=0;
            if (ReadRawRegisters(gx, gy, gz, ax, ay, az)) {
                sumDps += static_cast<double>(gx) / static_cast<double>(config_.gyroScaleLsbPerDegPerSec);
                validSamples++;
            }
            delay(kCalibrationDelayMs);
        }
        if (validSamples > 0) {
            gyroBiasDps_ = static_cast<float>(sumDps / static_cast<double>(validSamples));
            calibrated_ = true;
        } else {
            calibrated_ = false;
        }
        return calibrated_;
    }

    bool Imu::Read(float dtSec, ImuSample &outSample) {
          if (!initialized_ || dtSec <= 0.0f || config_.gyroScaleLsbPerDegPerSec <= 0.0f || config_.accelScaleLsbPerG <= 0.0f) {
            return false;      
        }
        int16_t gx=0, gy=0, gz=0, ax=0, ay=0, az=0;
        if (!ReadRawRegisters(gx, gy, gz, ax, ay, az)) {
            return false;
        }
        const float rawGyroDps = static_cast<float>(gx) / config_.gyroScaleLsbPerDegPerSec;
        const float calibratedGyroDps = rawGyroDps - gyroBiasDps_;

        const float axG = static_cast<float>(ax) / config_.accelScaleLsbPerG;
        const float ayG = static_cast<float>(ay) / config_.accelScaleLsbPerG;
        const float azG = static_cast<float>(az) / config_.accelScaleLsbPerG;
        const float rawAccelDeg = ComputeAccelAngleDeg(axG, ayG, azG);
        const float filteredAngleDeg = UpdateKalman(calibratedGyroDps, rawAccelDeg, dtSec);

        outSample.rawGyroX = gx;
        outSample.rawGyroY = gy;
        outSample.rawGyroZ = gz;
        outSample.rawAccelX = ax;
        outSample.rawAccelY = ay;
        outSample.rawAccelZ = az;

        outSample.rawGyroDps = rawGyroDps;
        outSample.calibratedGyroDps = calibratedGyroDps;
        outSample.accelXG = axG;
        outSample.accelYG = ayG;
        outSample.accelZG = azG;
        outSample.rawAccelDeg = rawAccelDeg;
        outSample.filteredAngleDeg = filteredAngleDeg;
        outSample.gyroBiasDps = gyroBiasDps_;
        outSample.timestampMs = millis();
        return true;

    }
    float Imu::GetGyroBiasDps() const {
        return gyroBiasDps_;
    }

    bool Imu::IsCalibrated() const {
        return calibrated_;
    }



    bool Imu::WriteRegister(uint8_t regAddr, uint8_t value){
        Wire.beginTransmission(config_.i2cAddress);
        Wire.write(regAddr);
        Wire.write(value);
        return Wire.endTransmission() == 0U;
    }
    bool Imu::ReadRawRegisters(int16_t &gx, int16_t &gy, int16_t &gz, int16_t &ax, int16_t &ay, int16_t &az){
        Wire.beginTransmission(config_.i2cAddress);
        Wire.write(kRegAccelXoutH);
        if (Wire.endTransmission(false) != 0U) {
            return false;
        }
        const uint8_t recieved = Wire.requestFrom(config_.i2cAddress, kBurstReadBytes, static_cast<uint8_t>(true));
        if (recieved != kBurstReadBytes){
            return false;
        }
        ax = static_cast<uint16_t>(static_cast<uint16_t>(Wire.read()) << 8U) | static_cast<uint16_t>(Wire.read());
        ay = static_cast<uint16_t>(static_cast<uint16_t>(Wire.read()) << 8U) | static_cast<uint16_t>(Wire.read());
        az = static_cast<uint16_t>(static_cast<uint16_t>(Wire.read()) << 8U) | static_cast<uint16_t>(Wire.read());

        (void)Wire.read();// Skip 2-byte temperature registers
        (void)Wire.read();
        gx = static_cast<uint16_t>(static_cast<uint16_t>(Wire.read()) << 8U) | static_cast<uint16_t>(Wire.read());
        gy = static_cast<uint16_t>(static_cast<uint16_t>(Wire.read()) << 8U) | static_cast<uint16_t>(Wire.read());
        gz = static_cast<uint16_t>(static_cast<uint16_t>(Wire.read()) << 8U) | static_cast<uint16_t>(Wire.read());
        return true;
    }
    float Imu::ComputeAccelAngleDeg(float axG, float ayG, float azG) const{
        return atan2f(ayG, sqrtf(axG * axG + azG * azG)) * RAD_TO_DEG;
    }
    float Imu::UpdateKalman(float gyroRateDps, float accelAngleDeg, float dtSec){
        if (dtSec<=0.0f){
            return angleDeg_;
        }
        // Predict angle from gyro rate
        angleDeg_ += gyroRateDps * dtSec;
        p_[0][0] += dtSec * (dtSec * p_[1][1] - p_[0][1] - p_[1][0] + config_.processAngleVar);
        p_[0][1] -= dtSec * p_[1][1];
        p_[1][0] -= dtSec * p_[1][1];
        p_[1][1] += config_.processBiasVar * dtSec;

        // Measurement update from accelerometer tilt angle
        const float innovation = accelAngleDeg - angleDeg_;
        const float innovationVar = p_[0][0] + config_.measureVar;
        const float k0 = p_[0][0] / innovationVar;
        const float k1 = p_[1][0] / innovationVar;

        angleDeg_ += k0 * innovation;
        gyroBiasDps_ += k1 * innovation;

        const float p00Temp = p_[0][0];
        const float p01Temp = p_[0][1];
        p_[0][0] -= k0 * p00Temp;
        p_[0][1] -= k0 * p01Temp;
        p_[1][0] -= k1 * p00Temp;
        p_[1][1] -= k1 * p01Temp;

  return angleDeg_;
    }