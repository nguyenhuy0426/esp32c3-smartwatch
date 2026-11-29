#include "drivers/mpu6050.h"

#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "debug/log.h"
#include "drivers/i2c_bus.h"

namespace {

constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelXoutH = 0x3B;
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegWhoAmI = 0x75;

constexpr uint8_t kClockPllGyroX = 0x01;  // wake up, stable clock source
constexpr uint8_t kDlpf44Hz = 0x03;
// +-8 g. The old default (+-2 g) clipped before the 2.5 g impact threshold.
constexpr uint8_t kAccelRange8g = 0x10;
constexpr float kLsbPerG = 4096.0f;
// +-500 deg/s: a brisk wrist turn reaches a few hundred deg/s.
constexpr uint8_t kGyroRange500dps = 0x08;
constexpr float kLsbPerDps = 65.5f;
constexpr size_t kBurstLen = 14;  // accel xyz, temperature, gyro xyz

bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(cfg::kMpuAddr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

int16_t be16(uint8_t hi, uint8_t lo) {
    return static_cast<int16_t>((uint16_t{hi} << 8) | lo);
}

}  // namespace

bool Mpu6050::begin() {
    Wire.beginTransmission(cfg::kMpuAddr);
    lastError_ = Wire.endTransmission();
    if (lastError_ != i2c::kOk) return false;
    bool ok = writeReg(kRegPwrMgmt1, kClockPllGyroX);
    delay(50);
    ok = ok && writeReg(kRegConfig, kDlpf44Hz) && writeReg(kRegAccelConfig, kAccelRange8g) &&
         writeReg(kRegGyroConfig, kGyroRange500dps);

    Wire.beginTransmission(cfg::kMpuAddr);
    Wire.write(kRegWhoAmI);
    Wire.endTransmission(false);
    if (Wire.requestFrom(cfg::kMpuAddr, static_cast<size_t>(1)) == 1) {
        Log.printf("[MPU] WHO_AM_I=0x%02X\n", Wire.read());
    }
    if (!ok) lastError_ = i2c::kNack;  // a configuration write was not acknowledged
    return ok;
}

bool Mpu6050::read(ppg::ImuReading& out) {
    Wire.beginTransmission(cfg::kMpuAddr);
    Wire.write(kRegAccelXoutH);
    const uint8_t err = Wire.endTransmission();
    if (err != i2c::kOk) {
        lastError_ = err;
        return false;
    }
    if (Wire.requestFrom(cfg::kMpuAddr, kBurstLen) != kBurstLen) {
        lastError_ = i2c::kShortRead;
        return false;
    }
    uint8_t b[kBurstLen];
    for (auto& v : b) v = static_cast<uint8_t>(Wire.read());
    out.ax = be16(b[0], b[1]) / kLsbPerG;
    out.ay = be16(b[2], b[3]) / kLsbPerG;
    out.az = be16(b[4], b[5]) / kLsbPerG;
    out.gx = be16(b[8], b[9]) / kLsbPerDps;  // b[6..7]: temperature
    out.gy = be16(b[10], b[11]) / kLsbPerDps;
    out.gz = be16(b[12], b[13]) / kLsbPerDps;
    return true;
}
