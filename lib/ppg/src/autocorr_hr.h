// Heart-rate estimation by normalised autocorrelation over a signal window.
//
// The pulse period is the lag at which the waveform best matches a shifted
// copy of itself. Unlike single-peak detection this uses every sample in the
// window, so it tolerates noise, missed peaks and dicrotic notches. The
// normalised correlation at that lag doubles as a signal-quality index (SQI).
//
// The window is quantised to int16 and correlated with integer MACs: the
// ESP32-C3 has no FPU, and soft-float made one estimate cost ~60 ms.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ppg {

struct AutocorrResult {
    bool valid = false;
    float bpm = 0.0f;
    float sqi = 0.0f;  // normalised autocorrelation at the chosen lag, [-1, 1]
    float lag = 0.0f;  // fractional period in samples
};

template <size_t Cap>
class AutocorrHr {
public:
    // A shorter-period peak this strong (relative to the best peak) wins, so we
    // do not report a fraction of the true rate when the best peak sits at a
    // multiple of the period.
    static constexpr float kSubharmonicRatio = 0.80f;

    template <typename Seq>
    AutocorrResult estimate(const Seq& x, size_t n, float fs, float bpmMin, float bpmMax) {
        AutocorrResult res;
        if (n > Cap || fs <= 0.0f || bpmMin <= 0.0f || bpmMax <= bpmMin) return res;

        const int kMin = std::max(2, static_cast<int>(std::floor(fs * 60.0f / bpmMax)));
        const int kMax = static_cast<int>(std::ceil(fs * 60.0f / bpmMin));
        if (2 * (kMax + 1) > static_cast<int>(n)) return res;  // need >= 2 periods

        removeMean(x, n);
        if (energy_[n] <= 0) return res;

        for (int k = kMin - 1; k <= kMax + 1; ++k) corr_[k] = normalisedCorr(n, k);

        const int best = strongestPeak(kMin, kMax);
        if (best < 0) return res;
        const int chosen = fundamental(best, kMin, kMax);

        res.lag = static_cast<float>(chosen) + parabolicOffset(chosen);
        res.bpm = 60.0f * fs / res.lag;
        res.sqi = corr_[chosen];
        res.valid = true;
        return res;
    }

private:
    static constexpr float kFullScale = 16383.0f;

    // Removes the mean and scales the window to +-kFullScale int16.
    template <typename Seq>
    void removeMean(const Seq& x, size_t n) {
        float mean = 0.0f;
        for (size_t i = 0; i < n; ++i) mean += x[i];
        mean /= static_cast<float>(n);
        float peak = 0.0f;
        for (size_t i = 0; i < n; ++i) peak = std::max(peak, std::fabs(x[i] - mean));
        const float scale = peak > 0.0f ? kFullScale / peak : 0.0f;
        energy_[0] = 0;
        for (size_t i = 0; i < n; ++i) {
            y_[i] = static_cast<int16_t>(std::lround((x[i] - mean) * scale));
            energy_[i + 1] = energy_[i] + int32_t{y_[i]} * y_[i];
        }
    }

    // Pearson-style normalisation over the overlapping part: no bias towards
    // short lags (unlike dividing by r(0)).
    float normalisedCorr(size_t n, int k) const {
        const size_t m = n - static_cast<size_t>(k);
        int64_t num = 0;
        for (size_t i = 0; i < m; ++i) num += int32_t{y_[i]} * y_[i + k];
        const float e1 = static_cast<float>(energy_[m]);
        const float e2 = static_cast<float>(energy_[n] - energy_[k]);
        const float den = std::sqrt(e1 * e2);
        return den > 0.0f ? static_cast<float>(num) / den : 0.0f;
    }

    bool isPeak(int k) const { return corr_[k] > corr_[k - 1] && corr_[k] >= corr_[k + 1]; }

    int strongestPeak(int lo, int hi) const {
        int best = -1;
        for (int k = lo; k <= hi; ++k) {
            if (isPeak(k) && (best < 0 || corr_[k] > corr_[best])) best = k;
        }
        return best;
    }

    // Shortest period whose peak is nearly as strong as the best one.
    int fundamental(int best, int kMin, int kMax) const {
        for (int div = best / kMin; div >= 2; --div) {
            const float target = static_cast<float>(best) / div;
            const int lo = std::max(kMin, static_cast<int>(std::floor(target * 0.85f)));
            const int hi = std::min(kMax, static_cast<int>(std::ceil(target * 1.15f)));
            const int cand = strongestPeak(lo, hi);
            if (cand >= 0 && corr_[cand] >= kSubharmonicRatio * corr_[best]) return cand;
        }
        return best;
    }

    float parabolicOffset(int k) const {
        const float a = corr_[k - 1], b = corr_[k], c = corr_[k + 1];
        const float denom = a - 2.0f * b + c;
        if (denom >= 0.0f) return 0.0f;
        return std::max(-0.5f, std::min(0.5f, 0.5f * (a - c) / denom));
    }

    int16_t y_[Cap] = {};
    int64_t energy_[Cap + 1] = {};
    float corr_[Cap / 2 + 2] = {};
};

}  // namespace ppg
