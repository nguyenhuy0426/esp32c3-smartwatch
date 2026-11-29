#include <unity.h>

#include <cmath>
#include <vector>

#include "agc.h"
#include "autocorr_hr.h"
#include "beat_detector.h"
#include "biquad.h"
#include "hr_tracker.h"
#include "ppg_pipeline.h"
#include "site_profile.h"
#include "spo2.h"
#include "synth.h"

using namespace ppg;

namespace {

constexpr float kPi = 3.14159265f;
constexpr float kFs = 50.0f;

// Steady-state amplitude of a filter's response to a unit sine.
template <typename Filter>
float sineGain(Filter& f, float freqHz, float fs) {
    const int settle = static_cast<int>(fs * 20.0f);
    const int measure = static_cast<int>(fs * 10.0f);
    float peak = 0.0f;
    for (int i = 0; i < settle + measure; ++i) {
        const float y = f.process(std::sin(2.0f * kPi * freqHz * i / fs));
        if (i >= settle) peak = std::max(peak, std::fabs(y));
    }
    return peak;
}

std::vector<float> sine(float bpm, float seconds, float fs) {
    std::vector<float> v(static_cast<size_t>(seconds * fs));
    for (size_t i = 0; i < v.size(); ++i) v[i] = std::sin(2.0f * kPi * (bpm / 60.0f) * i / fs);
    return v;
}

// Run a synthetic recording through the pipeline, return the last output.
PpgOutput runPipeline(const std::vector<PpgSample>& samples, PpgPipeline& p) {
    PpgOutput last;
    for (const auto& s : samples) last = p.push(s);
    return last;
}

}  // namespace

// ── Biquad / bandpass ────────────────────────────────────────────────────────

void test_lowpass_passes_low_and_attenuates_high() {
    Biquad lp = Biquad::lowpass(4.0f, kFs, 0.70710678f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 1.0f, sineGain(lp, 0.5f, kFs));
    lp.reset();
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.707f, sineGain(lp, 4.0f, kFs));
    lp.reset();
    TEST_ASSERT_LESS_THAN_FLOAT(0.2f, sineGain(lp, 12.0f, kFs));
}

void test_highpass_blocks_dc_and_passes_high() {
    Biquad hp = Biquad::highpass(0.5f, kFs, 0.70710678f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.707f, sineGain(hp, 0.5f, kFs));
    hp.reset();
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 1.0f, sineGain(hp, 3.0f, kFs));
    hp.reset();
    float y = 0.0f;
    for (int i = 0; i < 2000; ++i) y = hp.process(1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, y);
}

void test_bandpass_keeps_heart_band_and_rejects_rest() {
    PpgBandpass bp;
    bp.design(kFs, 0.5f, 4.0f);
    const float inBand[] = {0.7f, 1.0f, 1.5f, 2.0f, 2.5f};  // 42..150 BPM
    for (float f : inBand) {
        bp.reset();
        TEST_ASSERT_FLOAT_WITHIN(0.12f, 1.0f, sineGain(bp, f, kFs));
    }
    bp.reset();
    TEST_ASSERT_GREATER_THAN_FLOAT(0.8f, sineGain(bp, 3.0f, kFs));  // 180 BPM, LP roll-off
    bp.reset();
    TEST_ASSERT_LESS_THAN_FLOAT(0.02f, sineGain(bp, 0.1f, kFs));  // breathing / drift
    bp.reset();
    TEST_ASSERT_LESS_THAN_FLOAT(0.15f, sineGain(bp, 12.0f, kFs));
}

// ── Autocorrelation HR ───────────────────────────────────────────────────────

void test_autocorr_pure_sine() {
    AutocorrHr<512> ac;
    const float rates[] = {45.0f, 60.0f, 72.0f, 100.0f, 150.0f, 190.0f};
    for (float bpm : rates) {
        auto x = sine(bpm, 8.0f, kFs);
        AutocorrResult r = ac.estimate(x.data(), x.size(), kFs, 40.0f, 200.0f);
        TEST_ASSERT_TRUE(r.valid);
        TEST_ASSERT_FLOAT_WITHIN(1.0f, bpm, r.bpm);
        TEST_ASSERT_GREATER_THAN_FLOAT(0.9f, r.sqi);
    }
}

void test_autocorr_ppg_with_dicrotic_wave_no_harmonic_lock() {
    AutocorrHr<512> ac;
    PpgBandpass bp;
    const float rates[] = {50.0f, 65.0f, 80.0f, 110.0f, 140.0f, 175.0f};
    for (float bpm : rates) {
        synth::Params p;
        p.bpm = bpm;
        p.seconds = 12.0f;
        p.dicrotic = 0.6f;
        auto s = synth::generate(p);
        bp.design(kFs, 0.5f, 4.0f);
        std::vector<float> x;
        for (size_t i = 0; i < s.size(); ++i) {
            const float y = bp.process(-(static_cast<float>(s[i].ir) - p.dcIr));
            if (i >= s.size() - 400) x.push_back(y);
        }
        AutocorrResult r = ac.estimate(x.data(), x.size(), kFs, 40.0f, 200.0f);
        TEST_ASSERT_TRUE(r.valid);
        TEST_ASSERT_FLOAT_WITHIN(3.0f, bpm, r.bpm);
    }
}

void test_autocorr_white_noise_has_low_quality() {
    AutocorrHr<512> ac;
    PpgBandpass bp;
    bp.design(kFs, 0.5f, 4.0f);
    std::mt19937 rng(7);
    std::normal_distribution<float> g(0.0f, 1.0f);
    std::vector<float> x;
    for (int i = 0; i < 800; ++i) {
        const float y = bp.process(g(rng));
        if (i >= 400) x.push_back(y);
    }
    AutocorrResult r = ac.estimate(x.data(), x.size(), kFs, 40.0f, 200.0f);
    TEST_ASSERT_LESS_THAN_FLOAT(0.5f, r.sqi);
}

void test_autocorr_rejects_too_short_window() {
    AutocorrHr<512> ac;
    auto x = sine(60.0f, 2.0f, kFs);  // 100 samples < 2 * max lag (75)
    TEST_ASSERT_FALSE(ac.estimate(x.data(), x.size(), kFs, 40.0f, 200.0f).valid);
}

// ── Beat detector ────────────────────────────────────────────────────────────

void test_beat_detector_counts_beats_and_rate() {
    synth::Params p;
    p.bpm = 75.0f;
    p.seconds = 30.0f;
    auto s = synth::generate(p);
    PpgBandpass bp;
    bp.design(kFs, 0.5f, 4.0f);
    BeatDetector bd;
    bd.configure(kFs, 40.0f, 200.0f);
    int beats = 0;
    for (size_t i = 0; i < s.size(); ++i) {
        const float y = bp.process(-(static_cast<float>(s[i].ir) - p.dcIr));
        if (i < 50) continue;  // filter warm-up
        if (bd.push(y)) ++beats;
    }
    // ~29 s of signal at 75 BPM -> ~36 beats
    TEST_ASSERT_INT_WITHIN(2, 36, beats);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 75.0f, bd.bpm(kFs));
}

// ── Tracker ──────────────────────────────────────────────────────────────────

void lockAt(HrTracker& t, float bpm, float& now) {
    for (int i = 0; i < 3; ++i) t.update(now += 1.0f, bpm + (i - 1) * 0.5f, 0.9f, 0.0f, false);
}

void test_tracker_first_lock_needs_consistent_candidates() {
    HrTracker t;
    TEST_ASSERT_FALSE(t.update(1.0f, 72.0f, 0.9f, 0.0f, false));
    TEST_ASSERT_FALSE(t.update(2.0f, 140.0f, 0.9f, 0.0f, false));  // inconsistent
    TEST_ASSERT_FALSE(t.update(3.0f, 71.0f, 0.9f, 0.0f, false));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.bpm());
    TEST_ASSERT_FALSE(t.update(4.0f, 73.0f, 0.9f, 0.0f, false));
    TEST_ASSERT_TRUE(t.update(5.0f, 72.0f, 0.9f, 0.0f, false));    // 71, 73, 72 agree
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 72.0f, t.bpm());
}

void test_tracker_rejects_single_outlier() {
    HrTracker t;
    float now = 0.0f;
    lockAt(t, 72.0f, now);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 72.0f, t.bpm());
    TEST_ASSERT_FALSE(t.update(now += 1.0f, 144.0f, 0.9f, 0.0f, false));  // harmonic jump
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 72.0f, t.bpm());
    TEST_ASSERT_TRUE(t.update(now += 1.0f, 74.0f, 0.9f, 0.0f, false));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 72.7f, t.bpm());
}

void test_tracker_relocks_after_persistent_change() {
    HrTracker t;
    float now = 0.0f;
    lockAt(t, 70.0f, now);
    t.update(now += 1.0f, 100.0f, 0.9f, 0.0f, false);
    t.update(now += 1.0f, 101.0f, 0.9f, 0.0f, false);
    TEST_ASSERT_TRUE(t.update(now += 1.0f, 99.0f, 0.9f, 0.0f, false));
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 100.0f, t.bpm());
}

void test_tracker_relock_ignores_mediocre_candidates() {
    // A periodic interferer can produce consistent but lower-quality peaks.
    TrackerConfig cfg;
    HrTracker t(cfg);
    float now = 0.0f;
    lockAt(t, 67.0f, now);
    for (int i = 0; i < 5; ++i) t.update(now += 1.0f, 190.0f, cfg.sqiLock - 0.05f, 0.0f, false);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 67.0f, t.bpm());
}

void test_tracker_needs_quality_and_drops_after_hold() {
    TrackerConfig cfg;
    HrTracker t(cfg);
    float now = 0.0f;
    for (int i = 0; i < 5; ++i) TEST_ASSERT_FALSE(t.update(now += 1.0f, 72.0f, cfg.sqiLock - 0.1f, 0.0f, false));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.bpm());
    lockAt(t, 72.0f, now);
    TEST_ASSERT_FALSE(t.update(now += 1.0f, 72.0f, cfg.sqiMotion - 0.1f, 0.0f, true));  // motion needs higher SQI
    t.update(now += 20.0f, 0.0f, 0.0f, 0.0f, false);                     // long silence
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.bpm());
}

// ── SpO2 ─────────────────────────────────────────────────────────────────────

void test_spo2_ratio_of_ratios() {
    std::vector<float> ir(400), red(400);
    for (size_t i = 0; i < ir.size(); ++i) {
        const float s = std::sin(2.0f * kPi * 1.2f * i / kFs);
        ir[i] = 500.0f * s;   // AC/DC = 0.005
        red[i] = 180.0f * s;  // AC/DC = 0.003 -> R = 0.6
    }
    Spo2Result r = computeSpo2(ir.data(), red.data(), ir.size(), 100000.0f, 60000.0f, 0.7f);
    TEST_ASSERT_TRUE(r.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.6f, r.ratio);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 96.8f, r.spo2);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, r.corr);
}

void test_spo2_ignores_common_mode_interference() {
    // Ambient light leak: same absolute counts added to both channels.
    std::vector<float> ir(400), red(400);
    for (size_t i = 0; i < ir.size(); ++i) {
        const float s = std::sin(2.0f * kPi * 1.2f * i / kFs);
        const float amb = 2000.0f * std::sin(2.0f * kPi * 3.15f * i / kFs);
        ir[i] = 500.0f * s + amb;
        red[i] = 180.0f * s + amb;
    }
    Spo2Result r = computeSpo2(ir.data(), red.data(), ir.size(), 100000.0f, 60000.0f, 0.7f);
    TEST_ASSERT_TRUE(r.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.6f, r.ratio);
}

void test_spo2_invalid_outside_calibrated_range() {
    // Dorsal-wrist pulses showed R ~1.85: the fingertip calibration does not
    // apply there, so no SpO2 must be reported (instead of a clamped 70 %).
    std::vector<float> ir(400), red(400);
    for (size_t i = 0; i < ir.size(); ++i) {
        const float s = std::sin(2.0f * kPi * 1.1f * i / kFs);
        ir[i] = 400.0f * s;   // AC/DC = 0.002
        red[i] = 222.0f * s;  // AC/DC = 0.0037 -> R = 1.85
    }
    Spo2Result r = computeSpo2(ir.data(), red.data(), ir.size(), 200000.0f, 60000.0f, 0.7f);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.85f, r.ratio);
    TEST_ASSERT_FALSE(r.valid);
    // R = 1.3 would map to 58 % and used to be shown clamped as "70 %".
    r = computeSpo2(ir.data(), red.data(), ir.size(), 200000.0f, 60000.0f * 1.85f / 1.3f, 0.7f);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.3f, r.ratio);
    TEST_ASSERT_FALSE(r.valid);
}

void test_spo2_invalid_when_channels_uncorrelated() {
    std::vector<float> ir(400), red(400);
    for (size_t i = 0; i < ir.size(); ++i) {
        ir[i] = std::sin(2.0f * kPi * 1.2f * i / kFs);
        red[i] = std::sin(2.0f * kPi * 2.9f * i / kFs);
    }
    TEST_ASSERT_FALSE(computeSpo2(ir.data(), red.data(), ir.size(), 1e5f, 6e4f, 0.7f).valid);
}

void test_site_profiles_share_heart_rate_settings() {
    // The HR chain was validated against a manual pulse count and works on the
    // wrist too; only SpO2 depends on where the sensor sits.
    const PpgConfig f = siteConfig(Site::Finger, kFs);
    const PpgConfig w = siteConfig(Site::Wrist, kFs);
    TEST_ASSERT_EQUAL_FLOAT(kFs, w.fs);
    TEST_ASSERT_EQUAL_FLOAT(f.highpassHz, w.highpassHz);
    TEST_ASSERT_EQUAL_FLOAT(f.windowSec, w.windowSec);
    TEST_ASSERT_EQUAL_FLOAT(f.tracker.sqiLock, w.tracker.sqiLock);
    TEST_ASSERT_TRUE(f.spo2Enabled);
    TEST_ASSERT_FALSE(w.spo2Enabled);
}

void test_site_parse_and_name_round_trip() {
    Site s = Site::Finger;
    TEST_ASSERT_TRUE(parseSite("wrist", s));
    TEST_ASSERT_EQUAL(static_cast<int>(Site::Wrist), static_cast<int>(s));
    TEST_ASSERT_TRUE(parseSite("FINGER", s));
    TEST_ASSERT_EQUAL(static_cast<int>(Site::Finger), static_cast<int>(s));
    TEST_ASSERT_FALSE(parseSite("ankle", s));
    TEST_ASSERT_EQUAL(static_cast<int>(Site::Finger), static_cast<int>(s));  // untouched
    TEST_ASSERT_EQUAL_STRING("wrist", siteName(Site::Wrist));
    TEST_ASSERT_EQUAL_STRING("finger", siteName(Site::Finger));
}

// ── AGC ──────────────────────────────────────────────────────────────────────

void test_agc_converges_into_target_band_and_locks() {
    AgcConfig cfg;
    Agc agc(cfg);
    const float countsPerLevel = 1000.0f;  // DC scales linearly with LED current
    uint32_t now = 0;
    for (int i = 0; i < 20; ++i) {
        now += cfg.intervalMs;
        agc.update(countsPerLevel * agc.level(), now);
    }
    const float dc = countsPerLevel * agc.level();
    TEST_ASSERT_TRUE(agc.locked());
    TEST_ASSERT_TRUE(dc >= cfg.lowDc && dc <= cfg.highDc);
}

void test_agc_saturates_at_max_level_when_signal_weak() {
    AgcConfig cfg;
    Agc agc(cfg);
    uint32_t now = 0;
    for (int i = 0; i < 20; ++i) {
        now += cfg.intervalMs;
        agc.update(50.0f * agc.level(), now);  // weak: even 0xFF gives 12750
    }
    TEST_ASSERT_EQUAL_UINT8(cfg.ledMax, agc.level());
    TEST_ASSERT_TRUE(agc.locked());
}

void test_agc_reacquires_when_saturating() {
    AgcConfig cfg;
    Agc agc(cfg);
    uint32_t now = 0;
    for (int i = 0; i < 20; ++i) {
        now += cfg.intervalMs;
        agc.update(1000.0f * agc.level(), now);
    }
    TEST_ASSERT_TRUE(agc.locked());
    const uint8_t lockedLevel = agc.level();
    for (int i = 0; i < 20; ++i) {  // tissue contact changes: much brighter
        now += cfg.intervalMs;
        agc.update(std::min(262143.0f, 2500.0f * agc.level()), now);
    }
    TEST_ASSERT_LESS_THAN_UINT8(lockedLevel, agc.level());
    TEST_ASSERT_TRUE(2500.0f * agc.level() <= cfg.highDc);
}

// ── Pipeline end-to-end ──────────────────────────────────────────────────────

void test_pipeline_steady_rate_and_spo2() {
    const float rates[] = {55.0f, 72.0f, 95.0f, 130.0f};
    for (float bpm : rates) {
        synth::Params p;
        p.bpm = bpm;
        p.seconds = 40.0f;
        p.seed = static_cast<uint32_t>(bpm);
        PpgPipeline pipe;
        PpgOutput out = runPipeline(synth::generate(p), pipe);
        TEST_ASSERT_TRUE(out.contact);
        TEST_ASSERT_FLOAT_WITHIN(2.0f, bpm, out.bpm);
        TEST_ASSERT_FLOAT_WITHIN(1.5f, 96.8f, out.spo2);
        TEST_ASSERT_GREATER_THAN_FLOAT(0.7f, out.sqi);
    }
}

void test_pipeline_first_estimate_within_ten_seconds() {
    synth::Params p;
    p.seconds = 10.0f;
    PpgPipeline pipe;
    PpgOutput out = runPipeline(synth::generate(p), pipe);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 72.0f, out.bpm);
}

void test_pipeline_noisy_wrist_signal() {
    synth::Params p;
    p.bpm = 68.0f;
    p.seconds = 60.0f;
    p.piIr = 0.002f;     // weak wrist perfusion
    p.noiseFrac = 0.35f; // heavy noise
    p.wanderFrac = 3.0f;
    PpgPipeline pipe;
    PpgOutput out = runPipeline(synth::generate(p), pipe);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 68.0f, out.bpm);
}

void test_pipeline_tracks_rate_change() {
    synth::Params p;
    p.seconds = 70.0f;
    p.bpmAt = [](float t) { return t < 30.0f ? 70.0f : std::min(100.0f, 70.0f + (t - 30.0f) * 3.0f); };
    PpgPipeline pipe;
    PpgOutput out = runPipeline(synth::generate(p), pipe);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 100.0f, out.bpm);
}

void test_pipeline_holds_through_motion_burst() {
    synth::Params p;
    p.bpm = 80.0f;
    p.seconds = 40.0f;
    p.motionAt = [](float t) { return (t > 25.0f && t < 28.0f) ? 0.5f : 0.0f; };
    PpgPipeline pipe;
    float worst = 0.0f;
    for (const auto& s : synth::generate(p)) {
        const PpgOutput& o = pipe.push(s);
        if (o.updated && o.bpm > 0.0f && o.contact) worst = std::max(worst, std::fabs(o.bpm - 80.0f));
    }
    TEST_ASSERT_LESS_THAN_FLOAT(5.0f, worst);
}

void test_pipeline_contact_loss_resets() {
    synth::Params p;
    p.seconds = 20.0f;
    auto s = synth::generate(p);
    PpgPipeline pipe;
    runPipeline(s, pipe);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, pipe.output().bpm);
    PpgSample off{};
    off.ir = 800;
    off.red = 500;
    off.ledIr = 0x7F;
    off.ledRed = 0x7F;
    for (int i = 0; i < 50; ++i) pipe.push(off);
    TEST_ASSERT_FALSE(pipe.output().contact);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pipe.output().bpm);
}

void test_pipeline_survives_gain_change() {
    synth::Params p;
    p.seconds = 20.0f;
    auto first = synth::generate(p);
    p.seed = 9;
    p.dcIr = 160000.0f;  // brighter LED -> higher DC
    p.ledIr = 0xC0;
    auto second = synth::generate(p);
    PpgPipeline pipe;
    runPipeline(first, pipe);
    PpgOutput out = runPipeline(second, pipe);
    TEST_ASSERT_TRUE(out.contact);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 72.0f, out.bpm);
}

void test_pipeline_rejects_ambient_light_interference() {
    // Weak wrist pulse plus a strong aliased-flicker line common to both
    // channels (what the first real wrist capture looked like).
    synth::Params p;
    p.bpm = 67.0f;
    p.seconds = 60.0f;
    p.piIr = 0.0015f;
    p.dcIr = 170000.0f;
    p.dcRed = 85000.0f;
    p.commonCounts = 600.0f;  // >> IR pulse (255 counts p-p)
    p.commonHz = 3.15f;
    PpgPipeline pipe;
    float worst = 0.0f;
    int withHr = 0;
    for (const auto& s : synth::generate(p)) {
        const PpgOutput& o = pipe.push(s);
        if (!o.updated || o.bpm <= 0.0f) continue;
        ++withHr;
        worst = std::max(worst, std::fabs(o.bpm - 67.0f));
    }
    TEST_ASSERT_GREATER_THAN_INT(30, withHr);
    TEST_ASSERT_LESS_THAN_FLOAT(3.0f, worst);
}

void test_pipeline_wrist_pulse_with_high_red_ratio() {
    // Measured on the dorsal wrist: pulse R ~1.85, red DC ~0.3 x IR DC (AGC),
    // weak perfusion and some ambient common mode.
    synth::Params p;
    p.bpm = 64.0f;
    p.seconds = 60.0f;
    p.piIr = 0.002f;
    p.ratio = 1.85f;
    p.dcIr = 185000.0f;
    p.dcRed = 55000.0f;
    p.noiseFrac = 0.2f;
    p.commonCounts = 150.0f;
    PpgPipeline pipe;
    PpgOutput out = runPipeline(synth::generate(p), pipe);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 64.0f, out.bpm);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.spo2);  // uncalibrated site: no SpO2
}

// A clean pulse whose R (0.6, SpO2 ~97 %) the fingertip calibration accepts.
synth::Params fingertipLikeParams() {
    synth::Params p;
    p.bpm = 64.0f;
    p.seconds = 60.0f;
    p.dcIr = 185000.0f;
    p.dcRed = 55000.0f;
    return p;
}

void test_pipeline_wrist_profile_reports_heart_rate_but_no_spo2() {
    // At the wrist R ranged 0.5-1.85 at the same saturation, so even an
    // in-range ratio must not turn into a number that looks like SpO2.
    PpgPipeline pipe(siteConfig(Site::Wrist, kFs));
    const PpgOutput out = runPipeline(synth::generate(fingertipLikeParams()), pipe);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 64.0f, out.bpm);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.spo2);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.6f, out.ratioR);  // still reported for diagnostics
}

void test_pipeline_configure_switches_site_in_place() {
    const auto samples = synth::generate(fingertipLikeParams());
    const size_t half = samples.size() / 2;
    PpgPipeline pipe(siteConfig(Site::Wrist, kFs));
    for (size_t i = 0; i < half; ++i) pipe.push(samples[i]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pipe.output().spo2);

    pipe.configure(siteConfig(Site::Finger, kFs));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pipe.output().bpm);  // starts over
    for (size_t i = half; i < samples.size(); ++i) pipe.push(samples[i]);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 96.8f, pipe.output().spo2);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 64.0f, pipe.output().bpm);
}

void test_pipeline_configure_keeps_measured_sample_rate() {
    PpgPipeline pipe(siteConfig(Site::Wrist, kFs));
    pipe.setActualSampleRate(51.5f);
    pipe.configure(siteConfig(Site::Finger, kFs));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 51.5f, pipe.actualSampleRate());
}

void test_pipeline_ignores_noise_near_highpass_edge() {
    // Drift / vasomotion (~1/f^2 "brown" noise) without any pulse: after the
    // high-pass its energy sits just above the corner and looks like a slow
    // pulse. It must not produce a heart rate.
    synth::Params p;
    p.seconds = 40.0f;
    p.piIr = 0.0f;
    p.wanderFrac = 0.0f;
    p.noiseFrac = 0.0f;
    std::vector<PpgSample> s = synth::generate(p);
    std::mt19937 rng(3);
    std::normal_distribution<float> g(0.0f, 1.0f);
    float drift = 0.0f;
    for (auto& x : s) {
        drift = 0.999f * drift + g(rng);
        const float n = drift * 400.0f;
        x.ir = static_cast<uint32_t>(x.ir + n);
        x.red = static_cast<uint32_t>(x.red + 0.3f * n);
    }
    PpgPipeline pipe;
    int withHr = 0;
    for (const auto& x : s) {
        const PpgOutput& o = pipe.push(x);
        if (o.updated && o.bpm > 0.0f) ++withHr;
    }
    TEST_ASSERT_LESS_THAN_INT(3, withHr);
}

void test_pipeline_uses_actual_sample_rate() {
    // Sensor really runs 3 % fast: generated at 51.5 Hz, nominal config 50 Hz.
    synth::Params p;
    p.fs = 51.5f;
    p.seconds = 30.0f;
    PpgPipeline pipe;
    pipe.setActualSampleRate(51.5f);
    PpgOutput out = runPipeline(synth::generate(p), pipe);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 72.0f, out.bpm);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_lowpass_passes_low_and_attenuates_high);
    RUN_TEST(test_highpass_blocks_dc_and_passes_high);
    RUN_TEST(test_bandpass_keeps_heart_band_and_rejects_rest);
    RUN_TEST(test_autocorr_pure_sine);
    RUN_TEST(test_autocorr_ppg_with_dicrotic_wave_no_harmonic_lock);
    RUN_TEST(test_autocorr_white_noise_has_low_quality);
    RUN_TEST(test_autocorr_rejects_too_short_window);
    RUN_TEST(test_beat_detector_counts_beats_and_rate);
    RUN_TEST(test_tracker_first_lock_needs_consistent_candidates);
    RUN_TEST(test_tracker_rejects_single_outlier);
    RUN_TEST(test_tracker_relocks_after_persistent_change);
    RUN_TEST(test_tracker_relock_ignores_mediocre_candidates);
    RUN_TEST(test_tracker_needs_quality_and_drops_after_hold);
    RUN_TEST(test_spo2_ratio_of_ratios);
    RUN_TEST(test_spo2_ignores_common_mode_interference);
    RUN_TEST(test_spo2_invalid_outside_calibrated_range);
    RUN_TEST(test_spo2_invalid_when_channels_uncorrelated);
    RUN_TEST(test_site_profiles_share_heart_rate_settings);
    RUN_TEST(test_site_parse_and_name_round_trip);
    RUN_TEST(test_agc_converges_into_target_band_and_locks);
    RUN_TEST(test_agc_saturates_at_max_level_when_signal_weak);
    RUN_TEST(test_agc_reacquires_when_saturating);
    RUN_TEST(test_pipeline_steady_rate_and_spo2);
    RUN_TEST(test_pipeline_first_estimate_within_ten_seconds);
    RUN_TEST(test_pipeline_noisy_wrist_signal);
    RUN_TEST(test_pipeline_tracks_rate_change);
    RUN_TEST(test_pipeline_holds_through_motion_burst);
    RUN_TEST(test_pipeline_contact_loss_resets);
    RUN_TEST(test_pipeline_survives_gain_change);
    RUN_TEST(test_pipeline_rejects_ambient_light_interference);
    RUN_TEST(test_pipeline_wrist_pulse_with_high_red_ratio);
    RUN_TEST(test_pipeline_wrist_profile_reports_heart_rate_but_no_spo2);
    RUN_TEST(test_pipeline_configure_switches_site_in_place);
    RUN_TEST(test_pipeline_configure_keeps_measured_sample_rate);
    RUN_TEST(test_pipeline_ignores_noise_near_highpass_edge);
    RUN_TEST(test_pipeline_uses_actual_sample_rate);
    return UNITY_END();
}
