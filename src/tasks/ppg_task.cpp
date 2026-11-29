// Heart rate / SpO2 task: drains the MAX30102 FIFO every 20 ms, runs the PPG
// pipeline on each sample, steers the LED current (AGC) and publishes vitals.
// A sensor that fails (bus errors, or reset by a supply glitch and silent) is
// reported and re-initialised every second until it answers again.
#include <Arduino.h>

#include <cmath>

#include "agc.h"
#include "app_state.h"
#include "comm/ble_service.h"
#include "config.h"
#include "debug/diag.h"
#include "debug/log.h"
#include "debug/serial_console.h"
#include "drivers/i2c_bus.h"
#include "drivers/max30102.h"
#include "ppg_pipeline.h"
#include "sensor_health.h"
#include "settings/settings.h"
#include "site_profile.h"
#include "tasks/tasks.h"

namespace tasks {

namespace {

constexpr uint32_t kLedBusLockMs = 20;
constexpr uint32_t kRestartBusLockMs = 200;  // begin() soft-resets the chip (<= 100 ms)
constexpr uint32_t kRetryLogEvery = 10;      // failed restarts between two log lines
constexpr float kRateSmoothing = 0.2f;

// Lost after 5 failed reads in a row (100 ms) or 1 s without a sample (the
// sensor delivers 50 per second).
core::SensorHealthConfig healthConfig() {
    core::SensorHealthConfig c;
    c.maxErrors = 5;
    c.maxSilentMs = 1000;
    c.retryMs = 1000;
    return c;
}

ppg::PpgConfig pipelineConfig(ppg::Site site) { return ppg::siteConfig(site, cfg::kPpgOutputHz); }

ppg::AgcConfig agcConfig(float target, float low, float high) {
    ppg::AgcConfig c;
    c.ledInit = cfg::kPpgLedInit;
    c.targetDc = target;
    c.lowDc = low;
    c.highDc = high;
    c.saturationDc = cfg::kAgcSaturation;
    return c;
}

// Measures the sensor's real output rate against the CPU clock: the MAX30102
// oscillator tolerance would otherwise bias every BPM by the same percentage.
class RateMeter {
public:
    // Returns true when a new estimate is available.
    bool add(int samples, uint32_t nowMs, bool lostSamples) {
        if (startMs_ == 0 || lostSamples) {
            startMs_ = nowMs;
            count_ = 0;
            return false;
        }
        count_ += static_cast<uint32_t>(samples);
        const uint32_t dt = nowMs - startMs_;
        if (dt < cfg::kPpgRateWindowMs) return false;
        const float hz = static_cast<float>(count_) * 1000.0f / static_cast<float>(dt);
        hz_ = (hz_ > 0.0f) ? hz_ + kRateSmoothing * (hz - hz_) : hz;
        startMs_ = nowMs;
        count_ = 0;
        return true;
    }
    float hz() const { return hz_; }

private:
    uint32_t startMs_ = 0;
    uint32_t count_ = 0;
    float hz_ = 0.0f;
};

struct PpgContext {
    Max30102* sensor = nullptr;
    core::SensorHealth health{healthConfig()};
    uint32_t failedRestarts = 0;
    ppg::Site site = ppg::Site::Wrist;  // calibration the pipeline runs with
    ppg::PpgPipeline pipeline{pipelineConfig(ppg::Site::Wrist)};
    ppg::Agc agcIr{agcConfig(cfg::kAgcIrTarget, cfg::kAgcIrLow, cfg::kAgcIrHigh)};
    ppg::Agc agcRed{agcConfig(cfg::kAgcRedTarget, cfg::kAgcRedLow, cfg::kAgcRedHigh)};
    RateMeter rate;
    uint8_t ledIr = cfg::kPpgLedInit;   // levels actually written to the sensor
    uint8_t ledRed = cfg::kPpgLedInit;
    uint32_t sampleIndex = 0;
    uint32_t lastOverflows = 0;
    uint32_t lastAgcMs = 0;
    uint32_t lastHistoryMs = 0;
    uint32_t lastHealthMs = 0;
    uint32_t lastBeatMs = 0;
    uint32_t estimateUs = 0;   // CPU time of the last estimation cycle
    bool prevContact = false;
};

PpgContext g_ctx;  // static storage: the pipeline is ~19 KB

void applyLeds(PpgContext& c, uint8_t ir, uint8_t red) {
    if (ir == c.ledIr && red == c.ledRed) return;
    i2c::Guard bus(kLedBusLockMs);
    if (!bus.ok()) return;  // retried on the next AGC tick
    if (ir != c.ledIr) c.sensor->setLedIr(ir);
    if (red != c.ledRed) c.sensor->setLedRed(red);
    c.ledIr = ir;
    c.ledRed = red;
}

void onEstimate(PpgContext& c, const ppg::PpgOutput& out, uint32_t nowMs) {
    const int32_t bpm = static_cast<int32_t>(std::lround(out.bpm));
    const bool reliable = out.accepted && bpm > 0;
    const bool pushHistory = bpm > 0 && (c.lastHistoryMs == 0 || nowMs - c.lastHistoryMs >= cfg::kHistoryIntervalMs);
    if (pushHistory) c.lastHistoryMs = nowMs;
    core::MeasurementSession::Estimate e;
    e.bpm = out.bpm;
    e.reliable = reliable;
    e.spo2 = out.spo2;
    e.spo2Fresh = out.spo2Fresh;
    e.pi = out.perfusionIndex;
    e.moving = out.motionNow != ppg::MotionLevel::Still;
    app::update([&](AppState& s) {
        s.measurement.addEstimate(e);
        if (pushHistory) s.history.push(bpm);
    });
    if (console::mode() != console::Mode::Quiet) {
        console::printStats(nowMs, out, c.site, c.ledIr, c.ledRed, c.pipeline.actualSampleRate(),
                            c.sensor->overflowCount(), c.estimateUs);
    }
}

void processSamples(PpgContext& c, const Max30102::Sample* buf, int n, uint32_t nowMs) {
    // The IMU runs at 40 Hz in its own task: its latest peak-held measures
    // stand for the whole FIFO batch (one or two samples).
    const ppg::MotionMeasures motion = app::motionMeasures();
    const bool raw = console::mode() == console::Mode::Raw;
    for (int i = 0; i < n; ++i) {
        ppg::PpgSample s;
        s.ir = buf[i].ir;
        s.red = buf[i].red;
        s.ledIr = c.ledIr;
        s.ledRed = c.ledRed;
        s.motionG = motion.accelG;
        s.rotationDps = motion.gyroDps;
        s.accelRef = motion.accelRef;
        const uint32_t t0 = micros();
        const ppg::PpgOutput& out = c.pipeline.push(s);
        if (out.updated) c.estimateUs = micros() - t0;
        if (raw) console::printRaw(c.sampleIndex, nowMs, s);
        ++c.sampleIndex;
        if (out.beat) c.lastBeatMs = nowMs;
        if (out.updated) onEstimate(c, out, nowMs);
    }
}

void runAgc(PpgContext& c, const ppg::PpgOutput& out, uint32_t nowMs) {
    if (!out.contact) {
        if (c.prevContact) {
            c.agcIr.reset();
            c.agcRed.reset();
        }
        c.prevContact = false;
        applyLeds(c, c.agcIr.level(), c.agcRed.level());
        return;
    }
    c.prevContact = true;
    if (nowMs - c.lastAgcMs < cfg::kPpgAgcPeriodMs || out.dcIr <= 0.0f) return;
    c.lastAgcMs = nowMs;
    const uint8_t ir = c.agcIr.update(out.dcIr, nowMs);
    const uint8_t red = c.agcRed.update(out.dcRed, nowMs);
    applyLeds(c, ir, red);
}

// Shares the vitals and sends them over BLE once per second.
void commit(PpgContext& c, const Vitals& v, uint32_t nowMs) {
    bool fall = false;
    app::update([&](AppState& s) {
        s.vitals = v;
        if (!v.contact && s.measurement.state() == core::MeasurementSession::State::Running) {
            s.measurement.cancel();
        }
        s.measurement.update(nowMs);
        fall = s.fall.alert();
    });

    if (nowMs - c.lastHealthMs >= cfg::kHealthBlePeriodMs) {
        c.lastHealthMs = nowMs;
        ble::sendHealth(v, fall);
    }
}

void publish(PpgContext& c, const ppg::PpgOutput& out, uint32_t nowMs) {
    Vitals v;
    v.sensorOk = true;
    v.contact = out.contact;
    v.reliable = out.accepted;
    v.bpm = static_cast<int32_t>(std::lround(out.bpm));
    v.spo2 = static_cast<int32_t>(std::lround(out.spo2));
    v.quality = static_cast<uint8_t>(constrain(out.sqi * 100.0f, 0.0f, 100.0f));
    v.perfusionIndex = out.bpm > 0.0f ? out.perfusionIndex : 0.0f;  // only with a tracked pulse
    v.motion = out.motionNow;
    v.ledIr = c.ledIr;
    v.ledRed = c.ledRed;
    v.lastBeatMs = c.lastBeatMs;
    commit(c, v, nowMs);
}

// Picks up a site change (button / console / BLE) between FIFO reads.
void applySite(PpgContext& c) {
    const ppg::Site want = settings::site();
    if (want == c.site) return;
    c.site = want;
    c.pipeline.configure(pipelineConfig(want));  // restarts: a running measurement is cancelled
    Log.printf("[PPG] calibration -> %s\n", ppg::siteName(want));
}

// The sensor came back with its start-up settings: restart everything that
// depended on the old ones.
void restartSignalChain(PpgContext& c, uint32_t nowMs) {
    c.pipeline.configure(pipelineConfig(c.site));  // also ends a running measurement
    c.agcIr.reset();
    c.agcRed.reset();
    c.ledIr = c.ledRed = cfg::kPpgLedInit;  // what begin() wrote
    c.prevContact = false;
    c.lastOverflows = c.sensor->overflowCount();
    c.rate.add(0, nowMs, true);
}

void restartSensor(PpgContext& c, uint32_t nowMs) {
    bool ok = false;
    {
        i2c::Guard bus(kRestartBusLockMs);
        if (!bus.ok()) return;  // bus busy: try again next cycle
        if (c.health.busResetAdvised()) i2c::recover();
        ok = c.sensor->begin();
    }
    c.health.onInit(ok, nowMs);
    if (ok) {
        c.failedRestarts = 0;
        restartSignalChain(c, nowMs);
        if (c.health.losses() > 0) diag::sensorRecovered(diag::Dev::Ppg);
        else Log.println("[MAX30102] OK (late start)");
        return;
    }
    if (c.failedRestarts++ % kRetryLogEvery == 0) {
        Log.printf("[MAX30102] restart failed: %s (attempt %lu, retrying every %lu ms)\n",
                   c.sensor->errorText(), static_cast<unsigned long>(c.failedRestarts),
                   static_cast<unsigned long>(healthConfig().retryMs));
    }
}

void reportLoss(const PpgContext& c) {
    const bool silent = c.health.lastLoss() == core::SensorHealth::Loss::NoData;
    diag::sensorLost(diag::Dev::Ppg, silent ? "no samples for 1 s (reset by a supply glitch?)"
                                            : i2c::errorName(c.sensor->lastError()));
}

void publishSensorDown(PpgContext& c, uint32_t nowMs) {
    Vitals v;  // sensorOk = false, no contact: a running measurement is cancelled
    v.ledIr = c.ledIr;
    v.ledRed = c.ledRed;
    commit(c, v, nowMs);
}

// Console "ppgglitch": the sensor forgets its settings as after a supply glitch.
void simulateGlitch(PpgContext& c) {
    i2c::Guard bus(kRestartBusLockMs);
    if (!bus.ok()) return;
    c.sensor->resetToPowerOnState();
    Log.println("[DIAG] MAX30102 reset to its power-on state (simulated supply glitch)");
}

// Reads the FIFO. Returns the sample count, 0 when the bus was busy, -1 on a bus error.
int readSensor(PpgContext& c, Max30102::Sample* buf, bool& locked) {
    i2c::Guard bus(cfg::kPpgTaskPeriodMs);
    locked = bus.ok();
    return locked ? c.sensor->readFifo(buf, Max30102::kFifoDepth) : 0;
}

// Returns true when the sensor can be read this cycle; otherwise retries it
// when due and publishes "sensor error".
bool sensorReady(PpgContext& c) {
    if (diag::takePpgGlitchRequest()) simulateGlitch(c);
    if (c.health.ok()) return true;
    const uint32_t now = millis();
    if (c.health.retryDue(now)) restartSensor(c, now);
    if (c.health.ok()) return true;
    publishSensorDown(c, now);
    return false;
}

void runCycle(PpgContext& c, Max30102::Sample* buf) {
    applySite(c);
    bool locked = false;
    int n = readSensor(c, buf, locked);
    const bool busError = n < 0;
    if (busError) {
        diag::i2cError(diag::Dev::Ppg, c.sensor->lastError());
        n = 0;
    }
    const uint32_t now = millis();
    if (locked && c.health.onRead(!busError, n, now) == core::SensorHealth::Event::Lost) {
        reportLoss(c);
        publishSensorDown(c, now);
        return;
    }
    processSamples(c, buf, n, now);

    const ppg::PpgOutput& out = c.pipeline.output();
    runAgc(c, out, now);
    publish(c, out, now);

    const uint32_t ovf = c.sensor->overflowCount();
    if (c.rate.add(n, now, busError || ovf != c.lastOverflows)) {
        c.pipeline.setActualSampleRate(c.rate.hz());
    }
    c.lastOverflows = ovf;
}

}  // namespace

void ppgTask(void* arg) {
    const auto* boot = static_cast<const PpgTaskArgs*>(arg);
    PpgContext& c = g_ctx;
    c.sensor = boot->sensor;
    c.health.onInit(boot->ok, millis());
    if (!boot->ok) Log.println("[MAX30102] not working at boot: retrying every second");
    Max30102::Sample buf[Max30102::kFifoDepth];
    TickType_t lastWake = xTaskGetTickCount();
    diag::watch(diag::Task::Ppg);

    for (;;) {
        diag::alive(diag::Task::Ppg);
        if (sensorReady(c)) runCycle(c, buf);
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(cfg::kPpgTaskPeriodMs));
    }
}

}  // namespace tasks
