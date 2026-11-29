// Fuses per-window heart-rate candidates into a stable reading.
//
// - Locks (and re-locks after a large change) only when several consecutive
//   high-quality candidates agree, so a burst of noise or a periodic
//   interferer cannot hijack the reading.
// - While locked, follows small changes smoothly and rejects isolated jumps.
// - Holds the last value briefly when quality drops, then reports 0.
#pragma once

#include <cstddef>

namespace ppg {

struct TrackerConfig {
    float sqiLock = 0.40f;        // candidates allowed to (re)lock
    float sqiAccept = 0.30f;      // candidates allowed to update a lock
    float sqiMotion = 0.70f;      // minimum for either while moving
    float maxJumpBpm = 12.0f;     // per update while locked
    float lockSpreadBpm = 8.0f;   // agreement needed among lock candidates
    float alpha = 0.35f;          // smoothing of accepted candidates
    float holdSec = 6.0f;
    float fuseTolerance = 0.08f;  // beat-rate agreement for fusion (fraction)
    float beatWeight = 0.30f;
};

class HrTracker {
public:
    static constexpr size_t kLockCount = 3;

    explicit HrTracker(const TrackerConfig& cfg = TrackerConfig()) : cfg_(cfg) {}

    // acBpm/sqi: autocorrelation candidate; beatBpm: median beat rate (0 = none).
    // Returns true if the candidate was accepted into the reading.
    bool update(float nowSec, float acBpm, float sqi, float beatBpm, bool motion);
    void reset();

    float bpm() const { return bpm_; }

private:
    bool accept(float nowSec);
    bool tryLock(float cand, float nowSec);

    TrackerConfig cfg_;
    float bpm_ = 0.0f;
    float lastAcceptSec_ = 0.0f;
    float pending_[kLockCount] = {};
    size_t pendingCount_ = 0;
};

}  // namespace ppg
