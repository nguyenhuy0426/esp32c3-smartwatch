// Wrist-motion detection (IMU) and how the PPG pipeline reacts to it.
#include <unity.h>

#include <cmath>
#include <random>
#include <vector>

#include "../test_ppg/synth.h"
#include "motion.h"
#include "ppg_pipeline.h"
#include "site_profile.h"

using namespace ppg;

namespace {

constexpr float kPi = 3.14159265f;
constexpr float kImuHz = 40.0f;
constexpr float kPpgHz = 50.0f;

// A 6-axis IMU strapped to a wrist: tracks the gravity direction in the
// sensor frame while the wrist turns, adds linear acceleration, gyro offset
// and sensor noise.
class FakeImu {
public:
    explicit FakeImu(float gx = 0.0f, float gy = 0.0f, float gz = 1.0f, uint32_t seed = 1) : rng_(seed) {
        const float n = std::sqrt(gx * gx + gy * gy + gz * gz);
        g_[0] = gx / n;
        g_[1] = gy / n;
        g_[2] = gz / n;
    }

    void setBias(float x, float y, float z) {
        bias_[0] = x;
        bias_[1] = y;
        bias_[2] = z;
    }

    // rate: body angular rate (deg/s); lin: linear acceleration (g), sensor frame.
    ImuReading step(const float rate[3], const float lin[3]) {
        const float dt = 1.0f / kImuHz;
        const float w[3] = {rate[0] * kPi / 180.0f, rate[1] * kPi / 180.0f, rate[2] * kPi / 180.0f};
        // A world-fixed vector seen from the rotating body: dg/dt = g x w.
        const float d[3] = {g_[1] * w[2] - g_[2] * w[1], g_[2] * w[0] - g_[0] * w[2], g_[0] * w[1] - g_[1] * w[0]};
        float n = 0.0f;
        for (int i = 0; i < 3; ++i) {
            g_[i] += d[i] * dt;
            n += g_[i] * g_[i];
        }
        n = std::sqrt(n);
        for (float& v : g_) v /= n;

        ImuReading r;
        r.ax = g_[0] + lin[0] + kAccelNoise * gauss_(rng_);
        r.ay = g_[1] + lin[1] + kAccelNoise * gauss_(rng_);
        r.az = g_[2] + lin[2] + kAccelNoise * gauss_(rng_);
        r.gx = rate[0] + bias_[0] + kGyroNoise * gauss_(rng_);
        r.gy = rate[1] + bias_[1] + kGyroNoise * gauss_(rng_);
        r.gz = rate[2] + bias_[2] + kGyroNoise * gauss_(rng_);
        return r;
    }

    ImuReading still() {
        const float zero[3] = {0.0f, 0.0f, 0.0f};
        return step(zero, zero);
    }

private:
    static constexpr float kAccelNoise = 0.003f;  // g rms (MPU6050 at 44 Hz DLPF)
    static constexpr float kGyroNoise = 0.05f;    // deg/s rms
    std::mt19937 rng_;
    std::normal_distribution<float> gauss_{0.0f, 1.0f};
    float g_[3];
    float bias_[3] = {0.0f, 0.0f, 0.0f};
};

int samplesFor(float sec) { return static_cast<int>(sec * kImuHz); }

}  // namespace

// ── Classification ───────────────────────────────────────────────────────────

void test_classify_motion_levels() {
    MotionThresholds t;
    TEST_ASSERT_EQUAL(MotionLevel::Still, classifyMotion(0.0f, 0.0f, t));
    TEST_ASSERT_EQUAL(MotionLevel::Light, classifyMotion(t.lightG, 0.0f, t));
    TEST_ASSERT_EQUAL(MotionLevel::Light, classifyMotion(0.0f, t.lightDps, t));
    TEST_ASSERT_EQUAL(MotionLevel::Active, classifyMotion(t.activeG, 0.0f, t));
    TEST_ASSERT_EQUAL(MotionLevel::Active, classifyMotion(0.0f, t.activeDps, t));
    TEST_ASSERT_EQUAL_STRING("still", motionName(MotionLevel::Still));
    TEST_ASSERT_EQUAL_STRING("moving", motionName(MotionLevel::Active));
}

// ── Detector ─────────────────────────────────────────────────────────────────

void test_detector_reads_still_in_any_orientation_with_gyro_offset() {
    FakeImu imu(0.3f, -0.5f, 0.8f);
    imu.setBias(12.0f, -7.0f, 4.0f);  // MPU6050 zero-rate offset is up to +-20 deg/s
    MotionDetector det;
    float worstG = 0.0f, worstDps = 0.0f;
    for (int i = 0; i < samplesFor(10.0f); ++i) {
        const MotionMeasures& m = det.update(imu.still());
        worstG = std::max(worstG, m.accelG);
        worstDps = std::max(worstDps, m.gyroDps);
    }
    TEST_ASSERT_LESS_THAN_FLOAT(0.02f, worstG);   // no start-up transient
    TEST_ASSERT_LESS_THAN_FLOAT(1.0f, worstDps);
}

void test_detector_follows_slow_gyro_offset_drift() {
    FakeImu imu;
    MotionDetector det;
    float last = 0.0f;
    for (int i = 0; i < samplesFor(30.0f); ++i) {
        const float t = i / kImuHz;
        imu.setBias(0.2f * t, 0.0f, 0.0f);  // warms up by 6 deg/s over 30 s
        last = det.update(imu.still()).gyroDps;
    }
    TEST_ASSERT_LESS_THAN_FLOAT(1.5f, last);
}

void test_detector_wrist_turn_is_active_then_settles() {
    // A quick 90 degree turn of the forearm: |a| stays 1 g throughout, so the
    // old |a|-based measure did not see it at all.
    FakeImu imu;
    MotionDetector det;
    MotionThresholds t;
    for (int i = 0; i < samplesFor(5.0f); ++i) det.update(imu.still());

    const float turn[3] = {150.0f, 0.0f, 0.0f};
    const float none[3] = {0.0f, 0.0f, 0.0f};
    MotionLevel peak = MotionLevel::Still;
    for (int i = 0; i < samplesFor(0.6f); ++i) {
        const MotionMeasures& m = det.update(imu.step(turn, none));
        peak = std::max(peak, classifyMotion(m.accelG, m.gyroDps, t));
    }
    TEST_ASSERT_EQUAL(MotionLevel::Active, peak);

    int stillAfter = -1;
    for (int i = 0; i < samplesFor(6.0f); ++i) {
        const MotionMeasures& m = det.update(imu.still());
        if (stillAfter < 0 && classifyMotion(m.accelG, m.gyroDps, t) == MotionLevel::Still) stillAfter = i;
    }
    TEST_ASSERT_TRUE(stillAfter >= 0);
    TEST_ASSERT_LESS_THAN_FLOAT(4.0f, stillAfter / kImuHz);
}

void test_detector_small_finger_movement_is_light() {
    // Tendon movement from typing: tiny jolts, little rotation.
    FakeImu imu;
    MotionDetector det;
    MotionThresholds t;
    for (int i = 0; i < samplesFor(3.0f); ++i) det.update(imu.still());
    const float rate[3] = {0.0f, 0.0f, 0.0f};
    MotionLevel peak = MotionLevel::Still;
    for (int i = 0; i < samplesFor(4.0f); ++i) {
        const float tap = (i % 10 == 0) ? 0.06f : 0.0f;
        const float lin[3] = {0.0f, 0.0f, tap};
        const MotionMeasures& m = det.update(imu.step(rate, lin));
        peak = std::max(peak, classifyMotion(m.accelG, m.gyroDps, t));
    }
    TEST_ASSERT_EQUAL(MotionLevel::Light, peak);
}

void test_detector_jolt_is_held_then_decays() {
    FakeImu imu;
    MotionDetector det;
    for (int i = 0; i < samplesFor(3.0f); ++i) det.update(imu.still());
    const float rate[3] = {0.0f, 0.0f, 0.0f};
    const float jolt[3] = {0.5f, 0.0f, 0.0f};
    det.update(imu.step(rate, jolt));
    // Still visible to a consumer that samples a few readings later.
    for (int i = 0; i < 3; ++i) det.update(imu.still());
    TEST_ASSERT_GREATER_THAN_FLOAT(0.3f, det.measures().accelG);
    for (int i = 0; i < samplesFor(3.0f); ++i) det.update(imu.still());
    TEST_ASSERT_LESS_THAN_FLOAT(0.02f, det.measures().accelG);
}

void test_detector_accel_reference_follows_dominant_axis() {
    // Arm swing along y at 1.5 Hz: accelRef must carry that periodic,
    // signed waveform (a cadence reference for the pulse estimator).
    FakeImu imu;
    MotionDetector det;
    for (int i = 0; i < samplesFor(2.0f); ++i) det.update(imu.still());
    const float rate[3] = {0.0f, 0.0f, 0.0f};
    double num = 0.0, den1 = 0.0, den2 = 0.0;
    for (int i = 0; i < samplesFor(10.0f); ++i) {
        const float y = 0.2f * std::sin(2.0f * kPi * 1.5f * i / kImuHz);
        const float lin[3] = {0.0f, y, 0.0f};
        const float ref = det.update(imu.step(rate, lin)).accelRef;
        if (i < samplesFor(4.0f)) continue;  // dominant-axis choice settles
        num += ref * y;
        den1 += ref * ref;
        den2 += y * y;
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(0.9f, static_cast<float>(num / std::sqrt(den1 * den2)));
}

// ── Pipeline reaction ────────────────────────────────────────────────────────

namespace {

// Adds a strong periodic artefact (a different rate than the pulse, and a
// different red/IR ratio so IR-Red does not cancel it) while moving.
void addMotionArtefact(std::vector<PpgSample>& s, float fromSec, float toSec, float bpm, float counts,
                       float motionG) {
    for (size_t i = 0; i < s.size(); ++i) {
        const float t = i / kPpgHz;
        if (t < fromSec || t >= toSec) continue;
        const float a = counts * std::sin(2.0f * kPi * (bpm / 60.0f) * t);
        s[i].ir = static_cast<uint32_t>(s[i].ir + a);
        s[i].red = static_cast<uint32_t>(s[i].red + 0.2f * a);
        s[i].motionG = motionG;
    }
}

synth::Params fingerParams() {
    synth::Params p;
    p.bpm = 64.0f;
    p.seconds = 60.0f;
    p.dcIr = 185000.0f;
    p.dcRed = 55000.0f;
    return p;
}

}  // namespace

void test_pipeline_drops_active_motion_and_recovers() {
    synth::Params p;
    p.bpm = 64.0f;
    p.seconds = 70.0f;
    std::vector<PpgSample> s = synth::generate(p);
    addMotionArtefact(s, 30.0f, 45.0f, 100.0f, 3000.0f, 0.4f);

    PpgPipeline pipe;
    int updatesWhileMoving = 0, artefactReadings = 0;
    float bpmAtMotionEnd = -1.0f, bpmAt58 = 0.0f;
    for (size_t i = 0; i < s.size(); ++i) {
        const float t = i / kPpgHz;
        const PpgOutput& o = pipe.push(s[i]);
        if (!o.updated) continue;
        if (o.bpm > 85.0f) ++artefactReadings;
        if (t >= 30.0f && t < 45.0f) {
            ++updatesWhileMoving;
            TEST_ASSERT_EQUAL(MotionLevel::Active, o.motionNow);
            bpmAtMotionEnd = o.bpm;
        }
        if (t < 58.0f) bpmAt58 = o.bpm;
    }
    TEST_ASSERT_EQUAL(0, artefactReadings);
    TEST_ASSERT_GREATER_OR_EQUAL(13, updatesWhileMoving);  // keeps reporting at 1 Hz
    TEST_ASSERT_EQUAL_FLOAT(0.0f, bpmAtMotionEnd);         // stale value expired, not frozen
    // Back within ~13 s; the first windows are short (5 s) so HRV moves them a bit.
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 64.0f, bpmAt58);
}

void test_pipeline_motion_levels_now_and_in_window() {
    synth::Params p;
    p.seconds = 40.0f;
    std::vector<PpgSample> s = synth::generate(p);
    MotionThresholds t;
    for (size_t i = 0; i < s.size(); ++i) {
        const float sec = i / kPpgHz;
        if (sec >= 20.0f && sec < 21.0f) s[i].rotationDps = t.lightDps * 1.5f;
    }
    PpgPipeline pipe;
    MotionLevel nowAt25 = MotionLevel::Active, windowAt25 = MotionLevel::Still, windowAt35 = MotionLevel::Active;
    for (size_t i = 0; i < s.size(); ++i) {
        const PpgOutput& o = pipe.push(s[i]);
        if (!o.updated) continue;
        const float sec = i / kPpgHz;
        if (sec < 25.0f) {
            nowAt25 = o.motionNow;
            windowAt25 = o.motion;
        }
        if (sec < 35.0f) windowAt35 = o.motion;
    }
    TEST_ASSERT_EQUAL(MotionLevel::Still, nowAt25);    // the wrist is still again...
    TEST_ASSERT_EQUAL(MotionLevel::Light, windowAt25); // ...but the window holds the movement
    TEST_ASSERT_EQUAL(MotionLevel::Still, windowAt35); // until it has left the window
}

void test_pipeline_light_motion_freezes_spo2_but_keeps_heart_rate() {
    synth::Params p = fingerParams();
    std::vector<PpgSample> s = synth::generate(p);
    MotionThresholds t;
    for (size_t i = 0; i < s.size(); ++i) {
        if (i / kPpgHz >= 25.0f) s[i].motionG = t.lightG * 1.5f;
    }
    PpgPipeline pipe(siteConfig(Site::Finger, kPpgHz));
    int freshBefore = 0, freshDuring = 0;
    for (size_t i = 0; i < s.size(); ++i) {
        const PpgOutput& o = pipe.push(s[i]);
        if (!o.updated || !o.spo2Fresh) continue;
        if (i / kPpgHz < 25.0f) ++freshBefore;
        else ++freshDuring;
    }
    TEST_ASSERT_GREATER_THAN_INT(5, freshBefore);
    TEST_ASSERT_EQUAL(0, freshDuring);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pipe.output().spo2);  // held value expired
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 64.0f, pipe.output().bpm);
}

void test_pipeline_spo2_needs_minimum_perfusion() {
    synth::Params p = fingerParams();
    p.piIr = 0.0012f;  // weak pulse: PI ~0.1 %, R biased by noise
    p.noiseFrac = 0.05f;
    PpgPipeline pipe(siteConfig(Site::Finger, kPpgHz));
    int fresh = 0;
    for (const auto& x : synth::generate(p)) {
        const PpgOutput& o = pipe.push(x);
        if (o.updated && o.spo2Fresh) ++fresh;
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, pipe.output().bpm);
    TEST_ASSERT_LESS_THAN_FLOAT(pipe.config().spo2MinPi, pipe.output().perfusionIndex);
    TEST_ASSERT_EQUAL(0, fresh);
}

void test_pipeline_spo2_rejects_changing_contact_pressure() {
    // Pressing harder / softer moves both DC levels by several percent and
    // biases R (seen on finger captures). Such windows must not give SpO2.
    synth::Params p = fingerParams();
    std::vector<PpgSample> s = synth::generate(p);
    for (size_t i = 0; i < s.size(); ++i) {
        const float t = i / kPpgHz;
        const float tri = std::fabs(std::fmod(t, 16.0f) - 8.0f) / 8.0f;  // 0..1 triangle, period 16 s
        const float k = 1.0f + 0.10f * tri;
        s[i].ir = static_cast<uint32_t>(s[i].ir * k);
        s[i].red = static_cast<uint32_t>(s[i].red * k);
    }
    PpgPipeline pipe(siteConfig(Site::Finger, kPpgHz));
    int fresh = 0;
    for (const auto& x : s) {
        const PpgOutput& o = pipe.push(x);
        if (o.updated && o.spo2Fresh) ++fresh;
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(pipe.config().spo2MaxDcDriftPct, pipe.output().dcDriftPct);
    TEST_ASSERT_EQUAL(0, fresh);
}

void test_pipeline_steady_finger_reports_fresh_spo2_and_low_drift() {
    PpgPipeline pipe(siteConfig(Site::Finger, kPpgHz));
    int fresh = 0;
    for (const auto& x : synth::generate(fingerParams())) {
        const PpgOutput& o = pipe.push(x);
        if (o.updated && o.spo2Fresh) ++fresh;
    }
    TEST_ASSERT_GREATER_THAN_INT(30, fresh);
    TEST_ASSERT_LESS_THAN_FLOAT(1.0f, pipe.output().dcDriftPct);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 96.8f, pipe.output().spo2);
    TEST_ASSERT_GREATER_THAN_FLOAT(pipe.config().spo2MinPi, pipe.output().perfusionIndex);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_classify_motion_levels);
    RUN_TEST(test_detector_reads_still_in_any_orientation_with_gyro_offset);
    RUN_TEST(test_detector_follows_slow_gyro_offset_drift);
    RUN_TEST(test_detector_wrist_turn_is_active_then_settles);
    RUN_TEST(test_detector_small_finger_movement_is_light);
    RUN_TEST(test_detector_jolt_is_held_then_decays);
    RUN_TEST(test_detector_accel_reference_follows_dominant_axis);
    RUN_TEST(test_pipeline_drops_active_motion_and_recovers);
    RUN_TEST(test_pipeline_motion_levels_now_and_in_window);
    RUN_TEST(test_pipeline_light_motion_freezes_spo2_but_keeps_heart_rate);
    RUN_TEST(test_pipeline_spo2_needs_minimum_perfusion);
    RUN_TEST(test_pipeline_spo2_rejects_changing_contact_pressure);
    RUN_TEST(test_pipeline_steady_finger_reports_fresh_spo2_and_low_drift);
    return UNITY_END();
}
