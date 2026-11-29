// LED-current automatic gain control for one PPG channel.
//
// Every LED change disturbs the signal, so the AGC works in two phases:
//  ACQUIRE - after contact, steer the LED so the DC level lands in the target
//            band (proportional step: DC is ~linear in LED current).
//  LOCKED  - leave the LED alone; only re-acquire if the DC level stays near
//            saturation or collapses for a while.
#pragma once

#include <cstdint>

namespace ppg {

struct AgcConfig {
    uint8_t ledInit = 0x7F;
    uint8_t ledMin = 0x10;
    uint8_t ledMax = 0xFF;
    float targetDc = 130000.0f;   // ~50 % of the 18-bit range
    float lowDc = 70000.0f;
    float highDc = 200000.0f;
    float saturationDc = 240000.0f;
    uint32_t intervalMs = 300;    // time between acquire steps (DC must settle)
    uint32_t unlockMs = 1500;     // out-of-band time before re-acquiring
};

class Agc {
public:
    explicit Agc(const AgcConfig& cfg = AgcConfig()) : cfg_(cfg), level_(cfg.ledInit) {}

    // Feed the channel's current DC estimate; returns the (possibly new) LED level.
    uint8_t update(float dc, uint32_t nowMs);
    void reset();

    uint8_t level() const { return level_; }
    bool locked() const { return locked_; }
    const AgcConfig& config() const { return cfg_; }

private:
    bool inBandOrPinned(float dc) const;

    AgcConfig cfg_;
    uint8_t level_;
    bool locked_ = false;
    bool started_ = false;
    uint32_t lastStepMs_ = 0;
    uint32_t outOfBandSinceMs_ = 0;
    bool outOfBand_ = false;
};

}  // namespace ppg
