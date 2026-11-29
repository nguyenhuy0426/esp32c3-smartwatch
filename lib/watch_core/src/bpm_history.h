// Ring of periodic heart-rate snapshots plus the session min/max.
#pragma once

#include <cstddef>
#include <cstdint>

namespace core {

class BpmHistory {
public:
    static constexpr size_t kSize = 30;

    void push(int32_t bpm) {
        data_[head_] = bpm;
        head_ = (head_ + 1) % kSize;
        if (count_ < kSize) ++count_;
        if (!hasMinMax_ || bpm < min_) min_ = bpm;
        if (!hasMinMax_ || bpm > max_) max_ = bpm;
        hasMinMax_ = true;
    }

    size_t count() const { return count_; }
    // i = 0 is the oldest retained snapshot.
    int32_t at(size_t i) const { return data_[(head_ + kSize - count_ + i) % kSize]; }
    bool hasMinMax() const { return hasMinMax_; }
    int32_t min() const { return min_; }
    int32_t max() const { return max_; }

private:
    int32_t data_[kSize] = {};
    size_t head_ = 0;
    size_t count_ = 0;
    bool hasMinMax_ = false;
    int32_t min_ = 0;
    int32_t max_ = 0;
};

}  // namespace core
