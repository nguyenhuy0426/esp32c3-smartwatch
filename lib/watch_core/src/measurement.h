// Timed spot measurement, like the on-demand reading of a commercial watch:
// it collects the per-second estimates taken while the wearer keeps still and
// reports their medians (robust to the occasional outlier that slips past
// the tracker). Moving pauses progress; if the wearer cannot keep still until
// the timeout, the session fails with Outcome::Motion instead of returning a
// number computed from artefacts.
#pragma once

#include <cstddef>
#include <cstdint>

namespace core {

// Outside the class: a nested aggregate cannot be a default argument there.
struct MeasurementConfig {
    uint32_t minDurationMs = 20000;
    uint32_t timeoutMs = 45000;
    size_t minEstimates = 8;  // still, reliable heart-rate estimates
    size_t minSpo2 = 5;       // fresh SpO2 values for a SpO2 result
};

class MeasurementSession {
public:
    enum class State { Idle, Running, Done };
    enum class Outcome : uint8_t { None, Ok, Motion, NoSignal };

    using Config = MeasurementConfig;

    struct Estimate {
        float bpm = 0.0f;
        float spo2 = 0.0f;
        float pi = 0.0f;         // perfusion index, %
        bool reliable = false;   // heart rate accepted by the tracker this second
        bool spo2Fresh = false;  // spo2 computed from a clean window this second
        bool moving = false;     // wearer moved during this second
    };

    struct Result {
        Outcome outcome = Outcome::None;
        int32_t bpm = 0;   // 0 = unknown
        int32_t spo2 = 0;  // 0 = unknown / not measured
        float pi = 0.0f;
    };

    explicit MeasurementSession(const Config& cfg = Config()) : cfg_(cfg) {}

    // withSpo2: also wait (until the timeout) for enough SpO2 values.
    void start(uint32_t nowMs, bool withSpo2);
    void cancel();
    void addEstimate(const Estimate& e);
    void update(uint32_t nowMs);  // finishes the session when it can

    State state() const { return state_; }
    const Result& result() const { return result_; }
    size_t estimates() const { return bpmCount_; }
    bool moving() const { return moving_; }
    int progressPct(uint32_t nowMs) const;
    uint32_t startMs() const { return startMs_; }

private:
    static constexpr size_t kMaxEstimates = 48;  // >= timeout at 1 Hz

    bool enough() const;
    void finish(Outcome outcome);

    Config cfg_;
    State state_ = State::Idle;
    bool withSpo2_ = false;
    bool moving_ = false;
    uint32_t startMs_ = 0;
    float bpm_[kMaxEstimates] = {};
    float spo2_[kMaxEstimates] = {};
    float pi_[kMaxEstimates] = {};
    size_t bpmCount_ = 0, spo2Count_ = 0, piCount_ = 0;
    size_t total_ = 0, movingCount_ = 0;
    Result result_;
};

}  // namespace core
