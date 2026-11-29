// MAX30102 PPG sensor. Uses the SparkFun driver for configuration, but reads
// the FIFO itself in bursts: the SparkFun check() keeps only 4 samples and
// silently overwrites older ones when the task was blocked on the bus.
// All methods expect the caller to hold the I2C bus lock.
#pragma once

#include <MAX30105.h>

#include <cstdint>

class Max30102 {
public:
    struct Sample {
        uint32_t red;
        uint32_t ir;
    };

    static constexpr int kFifoDepth = 32;

    bool begin();  // false: cause in lastError(); checks that the settings took

    // Reads up to `cap` pending samples, oldest first. Returns the count
    // (0 if none) or -1 on a bus error (code in lastError()).
    int readFifo(Sample* out, int cap);
    uint8_t lastError() const { return lastError_; }
    // lastError() as text; for i2c::kNotApplied it names the register that
    // read back wrong. Valid until the next call.
    const char* errorText();

    // Puts the sensor in its power-on state, as a supply glitch does: it
    // keeps answering on the bus but stops sampling. Diagnostics only.
    void resetToPowerOnState();

    void setLedIr(uint8_t level);
    void setLedRed(uint8_t level);

    // Samples dropped by the sensor because its FIFO overflowed.
    uint32_t overflowCount() const { return overflows_; }

private:
    struct Mismatch {
        uint8_t reg, got, want, mask;
    };

    int fail(uint8_t code);
    uint8_t verifySettings();

    MAX30105 dev_;
    uint32_t overflows_ = 0;
    uint8_t lastError_ = 0;
    Mismatch mismatch_{};
    char errorText_[96] = {};
};
