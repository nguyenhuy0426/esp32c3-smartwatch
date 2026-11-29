// Minimal MPU6050/MPU6500 driver: accelerometer (+-8 g) and gyroscope
// (+-500 deg/s), raw registers. Methods expect the caller to hold the I2C
// bus lock.
#pragma once

#include <cstdint>

#include "motion.h"

class Mpu6050 {
public:
    bool begin();  // false: cause in lastError()
    bool read(ppg::ImuReading& out);  // one 14-byte burst: accel, temp, gyro
    uint8_t lastError() const { return lastError_; }  // Wire code of the last failure

private:
    uint8_t lastError_ = 0;
};
