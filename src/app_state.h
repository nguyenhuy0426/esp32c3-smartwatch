// State shared between tasks, guarded by one mutex.
// Readers take a copy with app::snapshot(); writers use app::update().
#pragma once

#include <cstdint>

#include "bpm_history.h"
#include "config.h"
#include "fall_detector.h"
#include "measurement.h"
#include "motion.h"
#include "soft_clock.h"

struct Vitals {
    bool sensorOk = false;
    bool contact = false;
    bool reliable = false;      // last estimate passed the quality gate
    int32_t bpm = 0;            // 0 = unknown
    int32_t spo2 = 0;           // 0 = unknown
    uint8_t quality = 0;        // 0..100, from the autocorrelation SQI
    float perfusionIndex = 0.0f;  // %, 0 = unknown (no tracked pulse)
    ppg::MotionLevel motion = ppg::MotionLevel::Still;  // during the last second
    uint8_t ledIr = 0;
    uint8_t ledRed = 0;
    uint32_t lastBeatMs = 0;
};

struct ImuState {
    bool ok = false;
    float ax = 0.0f, ay = 0.0f, az = 1.0f;
    float mag = 1.0f;
    ppg::MotionMeasures motion;  // see motion.h
};

struct AppState {
    Vitals vitals;
    ImuState imu;
    core::FallDetector fall;
    core::BpmHistory history;
    core::MeasurementSession measurement{core::MeasurementConfig{
        cfg::kMeasureDurationMs, cfg::kMeasureTimeoutMs, cfg::kMeasureMinEstimates, cfg::kMeasureMinSpo2}};
    core::SoftClock clock;
    int layout = 0;
    bool bleConnected = false;
};

namespace app {

void initState();
AppState snapshot();
ppg::MotionMeasures motionMeasures();

void lockState();
void unlockState();
AppState& stateRef();

template <typename Fn>
void update(Fn&& fn) {
    lockState();
    fn(stateRef());
    unlockState();
}

}  // namespace app
