#ifndef PID_IMU_H
#define PID_IMU_H


#include <stdint.h>

struct ImuSample{
    int16_t rawGyroX; //lsb
    int16_t rawGyroY;
    int16_t rawGyroZ;
    int16_t rawAccelX;
    int16_t rawAccelY;
    int16_t rawAccelZ;

    float rawGyroDps; // deg/s
    float calibratedGyroDps;

    float accelXG; //g
    float accelYG;
    float accelZG;

    float rawAccelDeg; //deg
    float filteredAngleDeg;
    float gyroBiasDps; //deg/s
    uint32_t timestampMs;

};
struct ImuConfig{
    uint8_t i2cAddress;
    uint32_t sdaPin;
    uint32_t sclPin;

    float accelScaleLsbPerG; //LSB/(g)
    float gyroScaleLsbPerDegPerSec; //LSB/(deg/s)
    float processAngleVar; //deg²
    float processBiasVar; // (deg/s)²
    float measureVar; //deg²
};

class Imu{
public:

    explicit Imu(const ImuConfig &config);
    bool Init();
    bool CalibrateBias(uint16_t sampleCount);
    bool Read(float dtSec, ImuSample &outSample);
    float GetGyroBiasDps() const;
    bool IsCalibrated() const;

private:
    bool WriteRegister(uint8_t regAddr, uint8_t value);
    bool ReadRawRegisters(int16_t &gx, int16_t &gy, int16_t &gz, int16_t &ax, int16_t &ay, int16_t &az);
    float ComputeAccelAngleDeg(float axG, float ayG, float azG) const;
    float UpdateKalman(float gyroRateDps, float accelAngleDeg, float dtSec);

    ImuConfig config_;
    float gyroBiasDps_;
    float angleDeg_;
    float p_[2][2];
    bool calibrated_;
    bool initialized_;
};




#endif //PID_IMU_H