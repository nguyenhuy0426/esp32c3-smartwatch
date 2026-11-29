#include "hr_tracker.h"

#include <algorithm>
#include <cmath>

#include "stats.h"

namespace ppg {

void HrTracker::reset() {
    bpm_ = 0.0f;
    lastAcceptSec_ = 0.0f;
    pendingCount_ = 0;
}

bool HrTracker::accept(float nowSec) {
    lastAcceptSec_ = nowSec;
    pendingCount_ = 0;
    return true;
}

// Collects strong candidates; (re)locks on their median once the last
// kLockCount of them agree.
bool HrTracker::tryLock(float cand, float nowSec) {
    if (pendingCount_ == kLockCount) {
        std::copy(pending_ + 1, pending_ + kLockCount, pending_);
        --pendingCount_;
    }
    pending_[pendingCount_++] = cand;
    if (pendingCount_ < kLockCount) return false;

    const auto mm = std::minmax_element(pending_, pending_ + kLockCount);
    if (*mm.second - *mm.first > cfg_.lockSpreadBpm) return false;
    float tmp[kLockCount];
    std::copy(pending_, pending_ + kLockCount, tmp);
    bpm_ = median(tmp, kLockCount);
    return accept(nowSec);
}

bool HrTracker::update(float nowSec, float acBpm, float sqi, float beatBpm, bool motion) {
    if (bpm_ > 0.0f && nowSec - lastAcceptSec_ > cfg_.holdSec) {
        bpm_ = 0.0f;
        pendingCount_ = 0;
    }
    if (!(acBpm > 0.0f)) return false;

    float cand = acBpm;
    if (beatBpm > 0.0f && std::fabs(beatBpm - acBpm) <= cfg_.fuseTolerance * acBpm) {
        cand = (1.0f - cfg_.beatWeight) * acBpm + cfg_.beatWeight * beatBpm;
    }

    const float motionFloor = motion ? cfg_.sqiMotion : 0.0f;
    if (bpm_ > 0.0f && std::fabs(cand - bpm_) <= cfg_.maxJumpBpm) {
        if (sqi < std::max(cfg_.sqiAccept, motionFloor)) return false;
        bpm_ += cfg_.alpha * (cand - bpm_);
        return accept(nowSec);
    }

    // Not locked yet, or far from the current reading.
    if (sqi < std::max(cfg_.sqiLock, motionFloor)) return false;
    return tryLock(cand, nowSec);
}

}  // namespace ppg
