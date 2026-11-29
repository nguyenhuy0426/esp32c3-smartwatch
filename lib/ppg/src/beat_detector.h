// Streaming systolic-peak detector for a bandpassed PPG (systole = maximum).
//
// A candidate starts when the signal rises above an adaptive threshold and is
// confirmed once no higher sample appears within a short look-ahead. It must
// cross zero between beats and respect a refractory period, which suppresses
// dicrotic-wave double counting.
#pragma once

#include <cstddef>
#include <cstdint>

namespace ppg {

class BeatDetector {
public:
    void configure(float fs, float bpmMin, float bpmMax);
    void reset();

    // Returns true when a beat is confirmed on this call.
    bool push(float y);

    // Tightens the refractory period around a trusted rate (0 = unknown).
    void setExpectedBpm(float bpm);

    // Median of recent beat-to-beat intervals as BPM; 0 if fewer than 3.
    float bpm(float fs) const;
    size_t intervalCount() const { return rriCount_; }

private:
    static constexpr size_t kHist = 32;      // >= look-ahead + 2 samples
    static constexpr size_t kMaxRri = 8;
    static constexpr float kThresholdFrac = 0.35f;
    static constexpr float kLookaheadSec = 0.22f;
    static constexpr float kEnvelopeTauSec = 3.0f;

    float histAt(uint32_t idx) const { return hist_[idx % kHist]; }
    void confirmCandidate();

    float minRri_ = 15.0f, maxRri_ = 75.0f;  // in samples
    uint32_t lookahead_ = 11;
    float envDecay_ = 0.993f;
    float refractory_ = 15.0f;
    float fs_ = 50.0f;

    float hist_[kHist] = {};
    uint32_t idx_ = 0;
    float env_ = 0.0f;
    bool armed_ = true;
    bool candActive_ = false;
    uint32_t candIdx_ = 0;
    float candVal_ = 0.0f;
    bool havePrev_ = false;
    float prevPos_ = 0.0f;

    float rri_[kMaxRri] = {};
    size_t rriHead_ = 0;
    size_t rriCount_ = 0;
};

}  // namespace ppg
