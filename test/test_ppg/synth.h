// Synthetic wrist-PPG generator used by the native unit tests.
// Model: per-beat blood-volume pulse (systolic + dicrotic Gaussian), HRV,
// respiratory baseline wander and white noise. Raw light intensity DROPS
// when blood volume rises, like a real reflective PPG sensor.
#pragma once

#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include "ppg_pipeline.h"

namespace synth {

struct Params {
    float fs          = 50.0f;
    float seconds     = 60.0f;
    float bpm         = 72.0f;
    float dcIr        = 100000.0f;
    float dcRed       = 60000.0f;
    float piIr        = 0.006f;   // IR pulse peak-to-peak / DC
    float ratio       = 0.60f;    // (AC/DC)red / (AC/DC)ir  -> SpO2 ~ 96.8 %
    float noiseFrac   = 0.10f;    // noise std / IR pulse p-p
    float wanderFrac  = 1.0f;     // respiratory wander amplitude / IR pulse p-p
    float hrvFrac     = 0.03f;    // beat-to-beat RR jitter (fraction)
    float dicrotic    = 0.45f;    // dicrotic wave amplitude vs systolic
    float commonCounts = 0.0f;    // additive interference, same counts in both channels
    float commonHz     = 3.15f;   // (ambient-light leak / aliased flicker)
    uint8_t ledIr     = 0x7F;
    uint8_t ledRed    = 0x7F;
    uint32_t seed     = 1;
    std::function<float(float)> bpmAt;     // optional: bpm as a function of time
    std::function<float(float)> motionAt;  // optional: motion (g) as a function of time
};

inline float pulseShape(float phase, float dicrotic) {
    const float s = (phase - 0.15f) / 0.07f;
    const float d = (phase - 0.45f) / 0.09f;
    return std::exp(-s * s) + dicrotic * std::exp(-d * d);
}

inline std::vector<ppg::PpgSample> generate(const Params& p) {
    std::mt19937 rng(p.seed);
    std::normal_distribution<float> gauss(0.0f, 1.0f);

    const size_t n = static_cast<size_t>(p.seconds * p.fs);
    std::vector<ppg::PpgSample> out;
    out.reserve(n);

    const float acIr  = p.dcIr * p.piIr;
    const float acRed = p.dcRed * p.piIr * p.ratio;
    const float peakNorm = 1.0f + p.dicrotic * 0.15f;  // rough max of pulseShape

    float phase = 0.0f;
    float rrScale = 1.0f;
    for (size_t i = 0; i < n; ++i) {
        const float t = static_cast<float>(i) / p.fs;
        const float bpm = p.bpmAt ? p.bpmAt(t) : p.bpm;
        phase += (bpm / 60.0f) / (p.fs * rrScale);
        if (phase >= 1.0f) {
            phase -= 1.0f;
            rrScale = 1.0f + p.hrvFrac * gauss(rng);
        }
        const float pulse = pulseShape(phase, p.dicrotic) / peakNorm;
        const float wander = p.wanderFrac * std::sin(2.0f * 3.14159265f * 0.25f * t);
        const float motion = p.motionAt ? p.motionAt(t) : 0.0f;
        // Motion artefacts: large broadband disturbance proportional to motion.
        const float artefact = motion > 0.0f ? motion * 40.0f * gauss(rng) : 0.0f;

        const float common = p.commonCounts * std::sin(2.0f * 3.14159265f * p.commonHz * t);
        const float ir  = p.dcIr  - acIr  * (pulse + wander * 0.5f + artefact + p.noiseFrac * gauss(rng)) + common;
        const float red = p.dcRed - acRed * (pulse + wander * 0.5f + artefact + p.noiseFrac * gauss(rng)) + common;

        ppg::PpgSample s;
        s.ir = static_cast<uint32_t>(std::max(0.0f, ir));
        s.red = static_cast<uint32_t>(std::max(0.0f, red));
        s.ledIr = p.ledIr;
        s.ledRed = p.ledRed;
        s.motionG = motion;
        out.push_back(s);
    }
    return out;
}

}  // namespace synth
