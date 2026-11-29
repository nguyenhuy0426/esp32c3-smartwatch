// Second-order IIR sections (RBJ cookbook designs) and the PPG bandpass.
#pragma once

#include <cstddef>

namespace ppg {

// Direct-form-II-transposed biquad, coefficients normalised so a0 == 1.
struct Biquad {
    float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
    float a1 = 0.0f, a2 = 0.0f;
    float z1 = 0.0f, z2 = 0.0f;

    float process(float x) {
        const float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }

    void reset() { z1 = z2 = 0.0f; }

    static Biquad lowpass(float cutoffHz, float fs, float q);
    static Biquad highpass(float cutoffHz, float fs, float q);
};

// 4th-order Butterworth high-pass (removes DC, breathing, slow drift)
// followed by a 2nd-order Butterworth low-pass (removes high-frequency noise).
// Designed at runtime for the actual sample rate.
class PpgBandpass {
public:
    void design(float fs, float highpassHz, float lowpassHz);
    float process(float x);
    void reset();

private:
    static constexpr size_t kSections = 3;
    Biquad sections_[kSections];
};

}  // namespace ppg
