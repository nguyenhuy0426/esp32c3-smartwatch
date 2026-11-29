#include "biquad.h"

#include <cmath>

namespace ppg {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Q factors of the two sections that make up a 4th-order Butterworth.
constexpr float kButter4Q1 = 0.54119610f;
constexpr float kButter4Q2 = 1.30656296f;
constexpr float kButter2Q = 0.70710678f;

Biquad normalised(double b0, double b1, double b2, double a0, double a1, double a2) {
    Biquad bq;
    bq.b0 = static_cast<float>(b0 / a0);
    bq.b1 = static_cast<float>(b1 / a0);
    bq.b2 = static_cast<float>(b2 / a0);
    bq.a1 = static_cast<float>(a1 / a0);
    bq.a2 = static_cast<float>(a2 / a0);
    return bq;
}

}  // namespace

Biquad Biquad::lowpass(float cutoffHz, float fs, float q) {
    const double w0 = 2.0 * kPi * cutoffHz / fs;
    const double cw = std::cos(w0);
    const double alpha = std::sin(w0) / (2.0 * q);
    return normalised((1.0 - cw) / 2.0, 1.0 - cw, (1.0 - cw) / 2.0,
                      1.0 + alpha, -2.0 * cw, 1.0 - alpha);
}

Biquad Biquad::highpass(float cutoffHz, float fs, float q) {
    const double w0 = 2.0 * kPi * cutoffHz / fs;
    const double cw = std::cos(w0);
    const double alpha = std::sin(w0) / (2.0 * q);
    return normalised((1.0 + cw) / 2.0, -(1.0 + cw), (1.0 + cw) / 2.0,
                      1.0 + alpha, -2.0 * cw, 1.0 - alpha);
}

void PpgBandpass::design(float fs, float highpassHz, float lowpassHz) {
    sections_[0] = Biquad::highpass(highpassHz, fs, kButter4Q1);
    sections_[1] = Biquad::highpass(highpassHz, fs, kButter4Q2);
    sections_[2] = Biquad::lowpass(lowpassHz, fs, kButter2Q);
}

float PpgBandpass::process(float x) {
    for (auto& s : sections_) x = s.process(x);
    return x;
}

void PpgBandpass::reset() {
    for (auto& s : sections_) s.reset();
}

}  // namespace ppg
