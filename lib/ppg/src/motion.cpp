#include "motion.h"

#include <algorithm>
#include <cmath>

namespace ppg {

namespace {

float emaAlpha(float tauSec, float rateHz) { return 1.0f - std::exp(-1.0f / (tauSec * rateHz)); }

float norm3(const float v[3]) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

}  // namespace

MotionLevel classifyMotion(float accelG, float gyroDps, const MotionThresholds& t) {
    if (accelG >= t.activeG || gyroDps >= t.activeDps) return MotionLevel::Active;
    if (accelG >= t.lightG || gyroDps >= t.lightDps) return MotionLevel::Light;
    return MotionLevel::Still;
}

const char* motionName(MotionLevel level) {
    switch (level) {
        case MotionLevel::Still: return "still";
        case MotionLevel::Light: return "light";
        default: return "moving";
    }
}

MotionDetector::MotionDetector(const MotionDetectorConfig& cfg)
    : cfg_(cfg),
      gravityAlpha_(emaAlpha(cfg.gravityTauSec, cfg.rateHz)),
      offsetAlpha_(emaAlpha(cfg.offsetTauSec, cfg.rateHz)),
      offsetSlowAlpha_(emaAlpha(cfg.offsetSlowTauSec, cfg.rateHz)),
      holdDecay_(std::exp(-1.0f / (cfg.holdTauSec * cfg.rateHz))),
      axisAlpha_(emaAlpha(cfg.axisTauSec, cfg.rateHz)) {}

void MotionDetector::reset() {
    seeded_ = false;
    out_ = MotionMeasures();
}

const MotionMeasures& MotionDetector::update(const ImuReading& r) {
    const float a[3] = {r.ax, r.ay, r.az};
    const float w[3] = {r.gx, r.gy, r.gz};
    if (!seeded_) {  // start from the first reading: no start-up transient
        std::copy(a, a + 3, gravity_);
        std::copy(w, w + 3, offset_);
        std::fill(energy_, energy_ + 3, 0.0f);
        seeded_ = true;
    }

    float dyn[3], rate[3];
    for (int i = 0; i < 3; ++i) {
        dyn[i] = a[i] - gravity_[i];
        gravity_[i] += gravityAlpha_ * dyn[i];
        rate[i] = w[i] - offset_[i];
    }
    const float gyro = norm3(rate);
    const float offsetAlpha = gyro < cfg_.offsetGateDps ? offsetAlpha_ : offsetSlowAlpha_;
    for (int i = 0; i < 3; ++i) offset_[i] += offsetAlpha * rate[i];

    out_.accelG = std::max(norm3(dyn), out_.accelG * holdDecay_);
    out_.gyroDps = std::max(gyro, out_.gyroDps * holdDecay_);

    int axis = 0;
    for (int i = 0; i < 3; ++i) {
        energy_[i] += axisAlpha_ * (dyn[i] * dyn[i] - energy_[i]);
        if (energy_[i] > energy_[axis]) axis = i;
    }
    out_.accelRef = dyn[axis];
    return out_;
}

}  // namespace ppg
