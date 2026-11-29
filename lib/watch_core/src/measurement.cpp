#include "measurement.h"

#include <algorithm>
#include <cmath>

namespace core {

namespace {

// Sorts in place.
float median(float* v, size_t n) {
    std::sort(v, v + n);
    return (n % 2) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

int pct(size_t have, size_t need) {
    return need == 0 ? 100 : static_cast<int>(std::min(have, need) * 100 / need);
}

}  // namespace

void MeasurementSession::start(uint32_t nowMs, bool withSpo2) {
    state_ = State::Running;
    withSpo2_ = withSpo2;
    moving_ = false;
    startMs_ = nowMs;
    bpmCount_ = spo2Count_ = piCount_ = total_ = movingCount_ = 0;
    result_ = Result();
}

void MeasurementSession::cancel() {
    state_ = State::Idle;
    moving_ = false;
    bpmCount_ = spo2Count_ = piCount_ = 0;
}

void MeasurementSession::addEstimate(const Estimate& e) {
    if (state_ != State::Running) return;
    ++total_;
    moving_ = e.moving;
    if (e.moving) {
        ++movingCount_;
        return;
    }
    if (e.reliable && e.bpm > 0.0f && bpmCount_ < kMaxEstimates) {
        bpm_[bpmCount_++] = e.bpm;
        if (e.pi > 0.0f && piCount_ < kMaxEstimates) pi_[piCount_++] = e.pi;
    }
    if (e.spo2Fresh && e.spo2 > 0.0f && spo2Count_ < kMaxEstimates) spo2_[spo2Count_++] = e.spo2;
}

bool MeasurementSession::enough() const {
    return bpmCount_ >= cfg_.minEstimates && (!withSpo2_ || spo2Count_ >= cfg_.minSpo2);
}

void MeasurementSession::update(uint32_t nowMs) {
    if (state_ != State::Running) return;
    const uint32_t elapsed = nowMs - startMs_;
    if (elapsed >= cfg_.minDurationMs && enough()) {
        finish(Outcome::Ok);
    } else if (elapsed >= cfg_.timeoutMs) {
        if (bpmCount_ >= cfg_.minEstimates) finish(Outcome::Ok);  // SpO2 stays unknown
        else if (movingCount_ >= 3 && movingCount_ * 3 >= total_) finish(Outcome::Motion);
        else finish(Outcome::NoSignal);
    }
}

void MeasurementSession::finish(Outcome outcome) {
    state_ = State::Done;
    result_ = Result();
    result_.outcome = outcome;
    if (outcome != Outcome::Ok) return;
    result_.bpm = static_cast<int32_t>(std::lround(median(bpm_, bpmCount_)));
    if (spo2Count_ >= cfg_.minSpo2) result_.spo2 = static_cast<int32_t>(std::lround(median(spo2_, spo2Count_)));
    if (piCount_ > 0) result_.pi = median(pi_, piCount_);
}

int MeasurementSession::progressPct(uint32_t nowMs) const {
    if (state_ == State::Done) return 100;
    if (state_ != State::Running || cfg_.minDurationMs == 0) return 0;
    const uint32_t elapsed = std::min(nowMs - startMs_, cfg_.minDurationMs);
    int p = static_cast<int>(uint64_t{elapsed} * 100u / cfg_.minDurationMs);
    p = std::min(p, pct(bpmCount_, cfg_.minEstimates));
    if (withSpo2_) p = std::min(p, pct(spo2Count_, cfg_.minSpo2));
    return p;
}

}  // namespace core
