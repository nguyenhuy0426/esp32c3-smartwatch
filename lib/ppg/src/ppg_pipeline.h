// Complete per-sample PPG processing chain (hardware independent):
//
//   raw IR/Red ─► contact detect ─► DC tracking ─► bandpass 0.7-4 Hz ─► invert
//        ├─► beat detector on IR-Red (instantaneous beats, median RR)
//        └─► 12 s window ─► every 1 s: autocorrelation HR + SQI on IR and IR-Red
//                                     ratio-of-ratios SpO2 + perfusion index
//                                     tracker (quality gate, outlier reject)
//
// Motion (IMU, see motion.h) is classified per sample:
//   Still   normal operation.
//   Light   the window is flagged: the tracker needs a higher SQI and SpO2 is
//           not updated until the movement has left the 12 s window.
//   Active  samples are dropped (mostly artefact, and the filters would ring
//           for seconds); the window restarts once the wrist is still. The
//           1 Hz updates continue, so the held reading expires instead of
//           freezing on screen.
//
// Why IR-Red: on the wrist the pulse is tiny (PI ~0.05-0.3 %) and ambient
// light leaking past the skin adds the same counts to both channels. The
// difference cancels that common-mode term but keeps most of the pulse,
// because the AGC holds the red DC well below the IR DC (pulse share of the
// difference = DCir - R*DCred). IR alone is used only when the window is
// clearly pulse-dominated and IR is the more periodic of the two.
//
// Feed it every sample with the LED levels in use; it restarts its signal
// path by itself when the LED current (gain) changes.
#pragma once

#include <cstddef>
#include <cstdint>

#include "autocorr_hr.h"
#include "beat_detector.h"
#include "biquad.h"
#include "hr_tracker.h"
#include "motion.h"
#include "ring_buffer.h"
#include "spo2.h"

namespace ppg {

struct PpgConfig {
    float fs = 50.0f;            // nominal sensor output rate (Hz)
    float highpassHz = 0.7f;     // tuned on wrist data: cuts 40-45 BPM vasomotion/drift
    float lowpassHz = 4.0f;
    float windowSec = 12.0f;
    float minWindowSec = 5.0f;   // first estimate as soon as this much is buffered
    float updateSec = 1.0f;
    float warmupSec = 1.0f;      // filter settling after a restart
    float bpmMin = 40.0f;
    float bpmMax = 200.0f;
    // Low-frequency physiological noise (vasomotion, drift) piles up near the
    // high-pass corner and mimics slow pulses, so candidates below
    // lowRateEdgeBpm need proportionally better quality (up to +penalty SQI).
    float lowRateEdgeBpm = 60.0f;
    float lowRateSqiPenalty = 0.15f;
    float lowRatePenaltySpanBpm = 15.0f;
    float dcTauSec = 1.0f;
    // Contact: IR must exceed max(contactMinCounts, contactCountsPerLed * ledIr).
    float contactCountsPerLed = 118.0f;
    float contactMinCounts = 5000.0f;
    float contactOffRatio = 0.6f;
    float contactOnSec = 0.2f;
    float contactOffSec = 0.3f;
    uint8_t gainSettleSamples = 3;
    MotionThresholds motion;
    // IR alone may be used only if, at the detected period, red follows IR by
    // less than this (counts ratio). Common-mode light leak gives ~1; the
    // wrist pulse gives R * DCred/DCir (~0.55 with the AGC targets).
    float cleanSlopeMax = 0.6f;
    bool spo2Enabled = true;     // false where no calibration holds (site_profile.h)
    float spo2MinSqi = 0.60f;
    float spo2MinCorr = 0.70f;
    // Low perfusion: the pulse sinks towards the noise and R is biased.
    float spo2MinPi = 0.20f;
    // Contact pressure changing (DC moving) also biases R; see dcDriftPct.
    float spo2MaxDcDriftPct = 5.0f;
    float spo2Alpha = 0.30f;
    float spo2HoldSec = 10.0f;
    TrackerConfig tracker;
};

struct PpgSample {
    uint32_t ir = 0;
    uint32_t red = 0;
    uint8_t ledIr = 0;
    uint8_t ledRed = 0;
    // Motion measures from the IMU (motion.h); all zero without one.
    float motionG = 0.0f;      // dynamic acceleration, peak-held (g)
    float rotationDps = 0.0f;  // angular rate, peak-held (deg/s)
    float accelRef = 0.0f;     // signed dynamic acceleration, dominant axis (g)
};

enum class PulseChannel : uint8_t { Ir = 0, Diff = 1 };

struct PpgOutput {
    bool contact = false;
    bool updated = false;   // an estimation cycle ran on this sample
    bool beat = false;      // a heartbeat was confirmed on this sample
    bool accepted = false;  // last cycle's HR candidate passed the tracker
    bool spo2Fresh = false; // spo2 was updated from a clean window this cycle
    MotionLevel motion = MotionLevel::Still;     // worst level inside the window
    MotionLevel motionNow = MotionLevel::Still;  // worst level during the last second
    PulseChannel channel = PulseChannel::Diff;  // source of bpmAutocorr
    float bpm = 0.0f;       // tracked heart rate, 0 = unknown
    float bpmAutocorr = 0.0f;
    float sqi = 0.0f;
    float bpmBeats = 0.0f;
    float spo2 = 0.0f;      // 0 = unknown
    float ratioR = 0.0f;
    float corrRedIr = 0.0f;
    float redIrSlope = 0.0f;
    float perfusionIndex = 0.0f;
    float dcDriftPct = 0.0f; // spread of the 1 s mean IR level over the window
    float dcIr = 0.0f;
    float dcRed = 0.0f;
    float pulse = 0.0f;     // filtered IR-Red pulse (systole up), for display
};

class PpgPipeline {
public:
    static constexpr size_t kCapacity = 640;  // max window samples (12.8 s at 50 Hz)

    explicit PpgPipeline(const PpgConfig& cfg = PpgConfig());

    // Applies a new configuration in place (e.g. another measurement site) and
    // starts over. Keeps the measured sample rate.
    void configure(const PpgConfig& cfg);

    const PpgOutput& push(const PpgSample& s);

    // Measured sensor output rate; corrects BPM for oscillator tolerance.
    void setActualSampleRate(float fs);

    void reset();  // full reset (contact lost)

    const PpgOutput& output() const { return out_; }
    const PpgConfig& config() const { return cfg_; }
    float actualSampleRate() const { return fsActual_; }

private:
    static constexpr size_t kMotionSlots = 16;

    bool updateContact(uint32_t ir, uint8_t ledIr);
    void restartSignalPath();  // gain change / new contact / motion; keeps tracked HR
    bool feedSignalPath(const PpgSample& s, MotionLevel level);
    void runEstimation(bool freshWindow);
    float dcDriftPct(size_t n) const;
    AutocorrResult estimatePulse(size_t n);
    float redFollowsIr(size_t n, float lag) const;
    void updateSpo2(float now, const Spo2Result& sp);
    MotionLevel motionInWindow() const;
    float effectiveSqi(const AutocorrResult& ac) const;
    float timeSec() const { return static_cast<float>(sampleCount_) / fsActual_; }

    PpgConfig cfg_;
    float fsActual_;
    float dcAlpha_;
    size_t windowLen_, minWindowLen_, updateLen_, warmupLen_;
    size_t contactOnLen_, contactOffLen_;

    PpgBandpass bpIr_, bpRed_;
    BeatDetector beats_;
    HrTracker tracker_;
    AutocorrHr<kCapacity> autocorr_;

    RingBuffer<float, kCapacity> winIr_, winRed_;
    RingBuffer<uint32_t, kCapacity> rawIr_, rawRed_;
    uint64_t sumRawIr_ = 0, sumRawRed_ = 0;

    MotionLevel motionSlots_[kMotionSlots] = {};  // per update cycle, samples in the window
    size_t motionHead_ = 0;
    MotionLevel cycleWindowMotion_ = MotionLevel::Still;
    MotionLevel cycleMotion_ = MotionLevel::Still;  // every sample of the cycle
    bool motionFlush_ = false;  // Active motion seen: restart the window when it ends
    size_t sinceUpdate_ = 0;

    PpgOutput out_;
    uint64_t sampleCount_ = 0;
    bool contact_ = false;
    size_t contactOnCount_ = 0, contactOffCount_ = 0;
    uint8_t ledIr_ = 0, ledRed_ = 0;
    uint8_t settle_ = 0;
    bool dcSeeded_ = false;
    float dcIr_ = 0.0f, dcRed_ = 0.0f;
    size_t warmup_ = 0;
    size_t cycleCount_ = 0;
    float lastSpo2Sec_ = 0.0f;
};

}  // namespace ppg
