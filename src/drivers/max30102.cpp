#include "drivers/max30102.h"

#include <Arduino.h>
#include <Wire.h>

#include <cstdio>

#include "config.h"
#include "drivers/i2c_bus.h"

namespace {

constexpr uint8_t kAddr = 0x57;
constexpr uint8_t kRegFifoWrPtr = 0x04;
constexpr uint8_t kRegOvfCounter = 0x05;
constexpr uint8_t kRegFifoRdPtr = 0x06;
constexpr uint8_t kRegFifoData = 0x07;
constexpr uint8_t kRegPartId = 0xFF;
constexpr uint8_t kPartId = 0x15;
constexpr int kBytesPerSample = 6;            // red + IR, 3 bytes each
constexpr int kMaxSamplesPerRead = 20;        // 120 bytes < Wire buffer (128)
constexpr uint32_t kSampleMask = 0x3FFFF;     // 18-bit ADC
constexpr int kSetupTries = 2;  // a lost write: once more at once, the bus just worked

// What MAX30105::setup() writes for the settings in config.h. Its register
// writes report no errors, so begin() reads them back.
static_assert(cfg::kPpgFifoAverage == 8 && cfg::kPpgLedModeRedIr == 2 && cfg::kPpgAdcRangeNa == 16384 &&
                  cfg::kPpgAdcSampleRate == 400 && cfg::kPpgPulseWidthUs == 411,
              "settings changed: update kExpected below");
struct Expected {
    uint8_t reg, mask, value;
};
constexpr Expected kExpected[] = {
    {0x08, 0xF0, 0x60 | 0x10},         // FIFO: average 8, roll over
    {0x09, 0xC7, 0x03},                // mode: running (not shut down / resetting), red + IR
    {0x0A, 0x7F, 0x60 | 0x0C | 0x03},  // ADC 16384 nA, 400 sps, 411 us
    {0x0C, 0xFF, cfg::kPpgLedInit},    // LED amplitudes: red ...
    {0x0D, 0xFF, cfg::kPpgLedInit},    // ... and IR
};

uint32_t read18(uint8_t b0, uint8_t b1, uint8_t b2) {
    return ((uint32_t{b0} << 16) | (uint32_t{b1} << 8) | b2) & kSampleMask;
}

}  // namespace

bool Max30102::begin() {
    uint8_t id = 0;
    lastError_ = i2c::readRegister(kAddr, kRegPartId, id);
    if (lastError_ == i2c::kOk && id != kPartId) lastError_ = i2c::kWrongId;
    if (lastError_ != i2c::kOk) return false;
    if (!dev_.begin(Wire, cfg::kI2cClockHz)) {  // reads the ID again
        lastError_ = i2c::kWrongId;
        return false;
    }
    for (int i = 0; i < kSetupTries; ++i) {
        dev_.setup(cfg::kPpgLedInit, cfg::kPpgFifoAverage, cfg::kPpgLedModeRedIr,
                   cfg::kPpgAdcSampleRate, cfg::kPpgPulseWidthUs, cfg::kPpgAdcRangeNa);
        dev_.clearFIFO();
        lastError_ = verifySettings();
        if (lastError_ != i2c::kNotApplied) break;  // set up, or a bus error for the caller
    }
    return lastError_ == i2c::kOk;
}

const char* Max30102::errorText() {
    if (lastError_ != i2c::kNotApplied) return i2c::errorName(lastError_);
    snprintf(errorText_, sizeof(errorText_), "%s: reg 0x%02X read 0x%02X, expected 0x%02X under mask 0x%02X",
             i2c::errorName(lastError_), mismatch_.reg, mismatch_.got, mismatch_.want, mismatch_.mask);
    return errorText_;
}

// A write lost on a disturbed bus would leave the sensor idle in its power-on
// state while begin() reported success.
uint8_t Max30102::verifySettings() {
    for (const Expected& e : kExpected) {
        uint8_t val = 0;
        const uint8_t err = i2c::readRegister(kAddr, e.reg, val);
        if (err != i2c::kOk) return err;
        if ((val & e.mask) != e.value) {
            mismatch_ = Mismatch{e.reg, val, e.value, e.mask};
            return i2c::kNotApplied;
        }
    }
    return i2c::kOk;
}

void Max30102::setLedIr(uint8_t level) { dev_.setPulseAmplitudeIR(level); }
void Max30102::setLedRed(uint8_t level) { dev_.setPulseAmplitudeRed(level); }

void Max30102::resetToPowerOnState() { dev_.softReset(); }

int Max30102::fail(uint8_t code) {
    lastError_ = code;
    return -1;
}

int Max30102::readFifo(Sample* out, int cap) {
    // The SparkFun register reads return 0 on a bus error, which would look
    // like an empty FIFO: read the pointers ourselves to see the error.
    uint8_t wr = 0, ovf = 0, rd = 0;
    uint8_t err = i2c::readRegister(kAddr, kRegFifoWrPtr, wr);
    if (err == i2c::kOk) err = i2c::readRegister(kAddr, kRegOvfCounter, ovf);
    if (err == i2c::kOk) err = i2c::readRegister(kAddr, kRegFifoRdPtr, rd);
    if (err != i2c::kOk) return fail(err);

    int pending = (wr - rd) & (kFifoDepth - 1);
    if (ovf > 0) {
        overflows_ += ovf;
        if (pending == 0) pending = kFifoDepth;  // full FIFO: pointers coincide
    }
    pending = min(pending, cap);

    int got = 0;
    while (got < pending) {
        const int chunk = min(pending - got, kMaxSamplesPerRead);
        Wire.beginTransmission(kAddr);
        Wire.write(kRegFifoData);
        err = Wire.endTransmission();
        if (err != i2c::kOk) return fail(err);
        const int bytes = chunk * kBytesPerSample;
        if (Wire.requestFrom(kAddr, static_cast<size_t>(bytes)) != static_cast<size_t>(bytes)) {
            return fail(i2c::kShortRead);
        }
        for (int i = 0; i < chunk; ++i) {
            uint8_t b[kBytesPerSample];
            for (auto& v : b) v = static_cast<uint8_t>(Wire.read());
            out[got].red = read18(b[0], b[1], b[2]);
            out[got].ir = read18(b[3], b[4], b[5]);
            ++got;
        }
    }
    return got;
}
