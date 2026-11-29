#pragma once

#include <algorithm>
#include <cstddef>

namespace ppg {

// Median of v[0..n). Reorders v in place; returns 0 for n == 0.
template <typename T>
T median(T* v, size_t n) {
    if (n == 0) return T{};
    std::sort(v, v + n);
    return (n % 2) ? v[n / 2] : static_cast<T>((v[n / 2 - 1] + v[n / 2]) / 2);
}

}  // namespace ppg
