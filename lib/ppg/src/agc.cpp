#include "agc.h"

#include <algorithm>
#include <cmath>

namespace ppg {

void Agc::reset() {
    level_ = cfg_.ledInit;
    locked_ = false;
    started_ = false;
    outOfBand_ = false;
}

bool Agc::inBandOrPinned(float dc) const {
    if (dc >= cfg_.lowDc && dc <= cfg_.highDc) return true;
    if (dc < cfg_.lowDc && level_ >= cfg_.ledMax) return true;   // as bright as it gets
    if (dc > cfg_.highDc && level_ <= cfg_.ledMin) return true;  // as dim as it gets
    return false;
}

uint8_t Agc::update(float dc, uint32_t nowMs) {
    if (!started_) {
        started_ = true;
        lastStepMs_ = nowMs;
        return level_;
    }

    if (locked_) {
        const bool bad = dc > cfg_.saturationDc || (dc < 0.5f * cfg_.lowDc && level_ < cfg_.ledMax);
        if (!bad) {
            outOfBand_ = false;
            return level_;
        }
        if (!outOfBand_) {
            outOfBand_ = true;
            outOfBandSinceMs_ = nowMs;
        }
        if (nowMs - outOfBandSinceMs_ < cfg_.unlockMs) return level_;
        locked_ = false;
        outOfBand_ = false;
        lastStepMs_ = nowMs - cfg_.intervalMs;  // step immediately
    }

    if (nowMs - lastStepMs_ < cfg_.intervalMs) return level_;
    lastStepMs_ = nowMs;

    if (inBandOrPinned(dc)) {
        locked_ = true;
        return level_;
    }

    // Proportional step towards the target; double when the reading is ~zero.
    const float scale = (dc > 1.0f) ? cfg_.targetDc / dc : 2.0f;
    const float next = std::round(static_cast<float>(level_) * scale);
    const float clamped = std::max<float>(cfg_.ledMin, std::min<float>(cfg_.ledMax, next));
    level_ = static_cast<uint8_t>(clamped);
    return level_;
}

}  // namespace ppg
