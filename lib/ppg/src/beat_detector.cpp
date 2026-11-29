#include "beat_detector.h"

#include <algorithm>
#include <cmath>

#include "stats.h"

namespace ppg {

void BeatDetector::configure(float fs, float bpmMin, float bpmMax) {
    fs_ = fs;
    minRri_ = fs * 60.0f / bpmMax;
    maxRri_ = fs * 60.0f / bpmMin;
    lookahead_ = static_cast<uint32_t>(std::lround(kLookaheadSec * fs));
    if (lookahead_ + 2 > kHist) lookahead_ = kHist - 2;
    envDecay_ = std::exp(-1.0f / (kEnvelopeTauSec * fs));
    reset();
}

void BeatDetector::reset() {
    idx_ = 0;
    env_ = 0.0f;
    armed_ = true;
    candActive_ = false;
    havePrev_ = false;
    rriHead_ = rriCount_ = 0;
    refractory_ = minRri_;
}

void BeatDetector::setExpectedBpm(float bpm) {
    refractory_ = minRri_;
    if (bpm > 0.0f) refractory_ = std::max(minRri_, 0.6f * fs_ * 60.0f / bpm);
}

bool BeatDetector::push(float y) {
    const uint32_t n = idx_++;
    hist_[n % kHist] = y;
    env_ *= envDecay_;
    if (y < 0.0f) armed_ = true;

    if (!candActive_) {
        const bool pastRefractory = !havePrev_ || (static_cast<float>(n) - prevPos_) >= refractory_;
        if (armed_ && y > kThresholdFrac * env_ && pastRefractory) {
            candActive_ = true;
            candIdx_ = n;
            candVal_ = y;
        }
        return false;
    }
    if (y > candVal_) {
        candIdx_ = n;
        candVal_ = y;
        return false;
    }
    if (n - candIdx_ < lookahead_) return false;
    confirmCandidate();
    return true;
}

void BeatDetector::confirmCandidate() {
    // Sub-sample peak position from a parabola through the 3 samples around it.
    float offset = 0.0f;
    if (candIdx_ > 0) {
        const float a = histAt(candIdx_ - 1), b = histAt(candIdx_), c = histAt(candIdx_ + 1);
        const float denom = a - 2.0f * b + c;
        if (denom < 0.0f) offset = std::max(-0.5f, std::min(0.5f, 0.5f * (a - c) / denom));
    }
    const float pos = static_cast<float>(candIdx_) + offset;

    // Clamp the amplitude update so one artefact cannot blind the detector.
    env_ = (env_ <= 0.0f) ? candVal_ : 0.8f * env_ + 0.2f * std::min(candVal_, 2.5f * env_);

    if (havePrev_) {
        const float rri = pos - prevPos_;
        if (rri >= minRri_ && rri <= maxRri_) {
            rri_[rriHead_] = rri;
            rriHead_ = (rriHead_ + 1) % kMaxRri;
            if (rriCount_ < kMaxRri) ++rriCount_;
        }
    }
    prevPos_ = pos;
    havePrev_ = true;
    armed_ = false;
    candActive_ = false;
}

float BeatDetector::bpm(float fs) const {
    if (rriCount_ < 3) return 0.0f;
    float tmp[kMaxRri];
    std::copy(rri_, rri_ + rriCount_, tmp);
    const float med = median(tmp, rriCount_);
    return med > 0.0f ? 60.0f * fs / med : 0.0f;
}

}  // namespace ppg
