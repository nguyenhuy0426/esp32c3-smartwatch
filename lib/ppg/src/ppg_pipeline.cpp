#include "ppg_pipeline.h"

#include <algorithm>
#include <cmath>
#include <cstdint>


namespace ppg {

namespace {

constexpr float kMaxRateDeviation = 0.2f;  // accept measured fs within +-20 % of nominal

size_t samplesFor(float sec, float fs) {
    return static_cast<size_t>(std::lround(sec * fs));
}

// IR minus Red, element-wise, without materialising a third buffer.
template <typename Ring>
struct DiffSeq {
    const Ring& a;
    const Ring& b;
    float operator[](size_t i) const { return a[i] - b[i]; }
};

}  // namespace

PpgPipeline::PpgPipeline(const PpgConfig& cfg) : cfg_(cfg), fsActual_(cfg.fs) { configure(cfg); }

void PpgPipeline::configure(const PpgConfig& cfg) {
    const float fsRatio = fsActual_ / cfg_.fs;
    cfg_ = cfg;
    fsActual_ = cfg.fs * fsRatio;
    dcAlpha_ = 1.0f - std::exp(-1.0f / (cfg.dcTauSec * cfg.fs));
    windowLen_ = std::min(kCapacity, samplesFor(cfg.windowSec, cfg.fs));
    minWindowLen_ = std::min(windowLen_, samplesFor(cfg.minWindowSec, cfg.fs));
    updateLen_ = std::max<size_t>(1, samplesFor(cfg.updateSec, cfg.fs));
    warmupLen_ = samplesFor(cfg.warmupSec, cfg.fs);
    contactOnLen_ = std::max<size_t>(1, samplesFor(cfg.contactOnSec, cfg.fs));
    contactOffLen_ = std::max<size_t>(1, samplesFor(cfg.contactOffSec, cfg.fs));
    tracker_ = HrTracker(cfg.tracker);
    bpIr_.design(cfg.fs, cfg.highpassHz, cfg.lowpassHz);
    bpRed_.design(cfg.fs, cfg.highpassHz, cfg.lowpassHz);
    beats_.configure(cfg.fs, cfg.bpmMin, cfg.bpmMax);
    winIr_.setLength(windowLen_);
    winRed_.setLength(windowLen_);
    rawIr_.setLength(windowLen_);
    rawRed_.setLength(windowLen_);
    reset();
}

void PpgPipeline::setActualSampleRate(float fs) {
    const float lo = cfg_.fs * (1.0f - kMaxRateDeviation);
    const float hi = cfg_.fs * (1.0f + kMaxRateDeviation);
    if (fs >= lo && fs <= hi) fsActual_ = fs;
}

void PpgPipeline::restartSignalPath() {
    bpIr_.reset();
    bpRed_.reset();
    beats_.reset();
    winIr_.clear();
    winRed_.clear();
    rawIr_.clear();
    rawRed_.clear();
    sumRawIr_ = sumRawRed_ = 0;
    dcSeeded_ = false;
    warmup_ = warmupLen_;
    cycleCount_ = 0;
    std::fill(motionSlots_, motionSlots_ + kMotionSlots, MotionLevel::Still);
    cycleWindowMotion_ = MotionLevel::Still;
}

void PpgPipeline::reset() {
    restartSignalPath();
    tracker_.reset();
    contact_ = false;
    contactOnCount_ = contactOffCount_ = 0;
    ledIr_ = ledRed_ = 0;
    settle_ = 0;
    motionFlush_ = false;
    cycleMotion_ = MotionLevel::Still;
    sinceUpdate_ = 0;
    lastSpo2Sec_ = 0.0f;
    out_ = PpgOutput();
}

bool PpgPipeline::updateContact(uint32_t ir, uint8_t ledIr) {
    const float thr = std::max(cfg_.contactMinCounts, cfg_.contactCountsPerLed * ledIr);
    const float value = static_cast<float>(ir);
    if (!contact_) {
        if (value < thr) {
            contactOnCount_ = 0;
        } else if (++contactOnCount_ >= contactOnLen_) {
            contact_ = true;
            contactOffCount_ = 0;
            restartSignalPath();
        }
    } else if (value >= thr * cfg_.contactOffRatio) {
        contactOffCount_ = 0;
    } else if (++contactOffCount_ >= contactOffLen_) {
        reset();
    }
    return contact_;
}

const PpgOutput& PpgPipeline::push(const PpgSample& s) {
    ++sampleCount_;
    out_.updated = false;
    out_.beat = false;

    if (!updateContact(s.ir, s.ledIr)) {
        out_.contact = false;
        return out_;
    }
    out_.contact = true;
    ++sinceUpdate_;

    const MotionLevel level = classifyMotion(s.motionG, s.rotationDps, cfg_.motion);
    cycleMotion_ = std::max(cycleMotion_, level);
    if (feedSignalPath(s, level)) {
        if (++cycleCount_ >= updateLen_) runEstimation(true);
    } else if (sinceUpdate_ >= updateLen_) {
        runEstimation(false);  // settling / warming up / moving: keep the 1 Hz cadence
    }
    return out_;
}

// Runs one sample through the signal path; returns true if it entered the window.
bool PpgPipeline::feedSignalPath(const PpgSample& s, MotionLevel level) {
    if (s.ledIr != ledIr_ || s.ledRed != ledRed_) {
        ledIr_ = s.ledIr;
        ledRed_ = s.ledRed;
        restartSignalPath();
        settle_ = cfg_.gainSettleSamples;
    }
    if (level == MotionLevel::Active) {
        motionFlush_ = true;
        return false;
    }
    if (motionFlush_) {
        motionFlush_ = false;
        restartSignalPath();
    }
    if (settle_ > 0) {
        --settle_;
        return false;
    }

    const float ir = static_cast<float>(s.ir);
    const float red = static_cast<float>(s.red);
    if (!dcSeeded_) {
        dcIr_ = ir;
        dcRed_ = red;
        dcSeeded_ = true;
    } else {
        dcIr_ += dcAlpha_ * (ir - dcIr_);
        dcRed_ += dcAlpha_ * (red - dcRed_);
    }
    out_.dcIr = dcIr_;
    out_.dcRed = dcRed_;

    // Light intensity drops when blood volume rises: invert so systole is a peak.
    const float pulseIr = -bpIr_.process(ir - dcIr_);
    const float pulseRed = -bpRed_.process(red - dcRed_);
    out_.pulse = pulseIr - pulseRed;

    if (warmup_ > 0) {
        --warmup_;
        return false;
    }

    out_.beat = beats_.push(out_.pulse);

    if (rawIr_.full()) {
        sumRawIr_ -= rawIr_.oldest();
        sumRawRed_ -= rawRed_.oldest();
    }
    rawIr_.push(s.ir);
    rawRed_.push(s.red);
    sumRawIr_ += s.ir;
    sumRawRed_ += s.red;
    winIr_.push(pulseIr);
    winRed_.push(pulseRed);
    cycleWindowMotion_ = std::max(cycleWindowMotion_, level);
    return true;
}

float PpgPipeline::effectiveSqi(const AutocorrResult& ac) const {
    const float below = (cfg_.lowRateEdgeBpm - ac.bpm) / cfg_.lowRatePenaltySpanBpm;
    return ac.sqi - cfg_.lowRateSqiPenalty * std::max(0.0f, std::min(1.0f, below));
}

MotionLevel PpgPipeline::motionInWindow() const {
    const size_t slots = std::min(kMotionSlots, (windowLen_ + updateLen_ - 1) / updateLen_);
    MotionLevel worst = MotionLevel::Still;
    for (size_t i = 0; i < slots; ++i) {
        worst = std::max(worst, motionSlots_[(motionHead_ + kMotionSlots - 1 - i) % kMotionSlots]);
    }
    return worst;
}

// Largest difference between the 1 s mean IR levels of the window, in % of
// DC. Pressing the sensor harder or softer moves DC and biases R.
float PpgPipeline::dcDriftPct(size_t n) const {
    const size_t block = updateLen_;
    if (n < 2 * block || sumRawIr_ == 0) return 0.0f;
    uint64_t lo = UINT64_MAX, hi = 0;
    for (size_t start = n % block; start + block <= n; start += block) {
        uint64_t sum = 0;
        for (size_t i = start; i < start + block; ++i) sum += rawIr_[i];
        lo = std::min(lo, sum);
        hi = std::max(hi, sum);
    }
    const double meanBlock = static_cast<double>(sumRawIr_) * block / n;
    return static_cast<float>(100.0 * static_cast<double>(hi - lo) / meanBlock);
}

// Counts ratio of the red component that repeats with IR's period:
// sum(red[i] * ir[i+L]) / sum(ir[i] * ir[i+L]).
float PpgPipeline::redFollowsIr(size_t n, float lag) const {
    const size_t k = static_cast<size_t>(std::lround(lag));
    if (k >= n) return 1.0f;
    float num = 0.0f, den = 0.0f;
    for (size_t i = 0; i + k < n; ++i) {
        num += winRed_[i] * winIr_[i + k];
        den += winIr_[i] * winIr_[i + k];
    }
    return den > 0.0f ? num / den : 1.0f;
}

AutocorrResult PpgPipeline::estimatePulse(size_t n) {
    using Ring = RingBuffer<float, kCapacity>;
    const AutocorrResult diff = autocorr_.estimate(DiffSeq<Ring>{winIr_, winRed_}, n, fsActual_, cfg_.bpmMin,
                                                   cfg_.bpmMax);
    out_.channel = PulseChannel::Diff;
    const AutocorrResult ir = autocorr_.estimate(winIr_, n, fsActual_, cfg_.bpmMin, cfg_.bpmMax);
    if (!ir.valid || (diff.valid && ir.sqi <= diff.sqi)) return diff;
    // IR is more periodic: make sure that periodicity is not common-mode light.
    if (redFollowsIr(n, ir.lag) >= cfg_.cleanSlopeMax) return diff;
    out_.channel = PulseChannel::Ir;
    return ir;
}

void PpgPipeline::updateSpo2(float now, const Spo2Result& sp) {
    out_.ratioR = sp.ratio;
    out_.corrRedIr = sp.corr;
    out_.redIrSlope = sp.redIrSlope;
    out_.perfusionIndex = sp.perfusionIndex;
    // Only with a tracked pulse (R of a window without one is not arterial),
    // a still window, enough perfusion and steady contact pressure.
    const bool pulse = out_.bpm > 0.0f && out_.sqi >= cfg_.spo2MinSqi;
    const bool clean = out_.motion == MotionLevel::Still && sp.perfusionIndex >= cfg_.spo2MinPi &&
                       out_.dcDriftPct <= cfg_.spo2MaxDcDriftPct;
    if (cfg_.spo2Enabled && sp.valid && pulse && clean) {
        out_.spo2 = (out_.spo2 > 0.0f) ? out_.spo2 + cfg_.spo2Alpha * (sp.spo2 - out_.spo2) : sp.spo2;
        out_.spo2Fresh = true;
        lastSpo2Sec_ = now;
    }
}

// freshWindow: the window received a full update of new samples. Otherwise
// (settling, warming up, moving) nothing is estimated from the stale window;
// the cycle only advances the hold timers and the motion status.
void PpgPipeline::runEstimation(bool freshWindow) {
    cycleCount_ = 0;
    sinceUpdate_ = 0;
    motionSlots_[motionHead_] = cycleWindowMotion_;
    motionHead_ = (motionHead_ + 1) % kMotionSlots;
    cycleWindowMotion_ = MotionLevel::Still;

    out_.updated = true;
    out_.spo2Fresh = false;
    out_.motion = motionInWindow();
    out_.motionNow = cycleMotion_;
    cycleMotion_ = MotionLevel::Still;
    const float now = timeSec();
    const size_t n = winIr_.size();
    const bool enough = freshWindow && n >= minWindowLen_;

    Spo2Result sp;
    AutocorrResult ac;
    if (enough) {
        const float dcIr = static_cast<float>(sumRawIr_) / static_cast<float>(n);
        const float dcRed = static_cast<float>(sumRawRed_) / static_cast<float>(n);
        sp = computeSpo2(winIr_, winRed_, n, dcIr, dcRed, cfg_.spo2MinCorr);
        ac = estimatePulse(n);
        out_.dcDriftPct = dcDriftPct(n);
    }
    out_.bpmAutocorr = ac.valid ? ac.bpm : 0.0f;
    out_.sqi = ac.valid ? effectiveSqi(ac) : 0.0f;
    out_.bpmBeats = beats_.bpm(fsActual_);
    out_.accepted = tracker_.update(now, out_.bpmAutocorr, out_.sqi, out_.bpmBeats,
                                    out_.motion != MotionLevel::Still);
    out_.bpm = tracker_.bpm();
    beats_.setExpectedBpm(out_.bpm);

    if (enough) updateSpo2(now, sp);
    if (out_.spo2 > 0.0f && now - lastSpo2Sec_ > cfg_.spo2HoldSec) out_.spo2 = 0.0f;
}

}  // namespace ppg
