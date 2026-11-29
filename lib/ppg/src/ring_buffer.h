// Ring buffer with static storage (N) and a runtime length limit, indexed
// oldest-first. No heap allocation.
#pragma once

#include <cstddef>

namespace ppg {

template <typename T, size_t N>
class RingBuffer {
public:
    // Limit the number of retained elements (clamped to N). Clears the buffer.
    void setLength(size_t len) {
        len_ = (len == 0 || len > N) ? N : len;
        clear();
    }

    void push(const T& v) {
        data_[head_] = v;
        head_ = (head_ + 1) % len_;
        if (size_ < len_) ++size_;
    }

    // Element that the next push() will overwrite (only meaningful when full()).
    const T& oldest() const { return data_[full() ? head_ : 0]; }

    // i = 0 is the oldest element, size()-1 the newest.
    const T& operator[](size_t i) const { return data_[(head_ + len_ - size_ + i) % len_]; }

    size_t size() const { return size_; }
    size_t length() const { return len_; }
    bool full() const { return size_ == len_; }
    void clear() { head_ = size_ = 0; }

private:
    T data_[N] = {};
    size_t len_ = N;
    size_t head_ = 0;
    size_t size_ = 0;
};

}  // namespace ppg
