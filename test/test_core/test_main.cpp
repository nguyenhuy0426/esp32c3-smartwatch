#include <unity.h>

#include "bpm_history.h"
#include "command_args.h"
#include "crash_streak.h"
#include "fall_detector.h"
#include "firmware_trial.h"
#include "line_reader.h"
#include "measurement.h"
#include "pairing_gate.h"
#include "passkey.h"
#include "press_classifier.h"
#include "sensor_health.h"
#include "soft_clock.h"
#include "unsecured_links.h"

using namespace core;

// ── Clock ────────────────────────────────────────────────────────────────────

void test_parse_valid_datetime() {
    DateTime dt;
    TEST_ASSERT_TRUE(parseDateTime("2025-01-15 08:30:05", dt));
    TEST_ASSERT_EQUAL(2025, dt.year);
    TEST_ASSERT_EQUAL(1, dt.month);
    TEST_ASSERT_EQUAL(15, dt.day);
    TEST_ASSERT_EQUAL(8, dt.hour);
    TEST_ASSERT_EQUAL(30, dt.minute);
    TEST_ASSERT_EQUAL(5, dt.second);
}

void test_parse_rejects_bad_input() {
    DateTime dt;
    TEST_ASSERT_FALSE(parseDateTime(nullptr, dt));
    TEST_ASSERT_FALSE(parseDateTime("2025-01-15", dt));
    TEST_ASSERT_FALSE(parseDateTime("2025-13-01 00:00:00", dt));
    TEST_ASSERT_FALSE(parseDateTime("2025-02-30 00:00:00", dt));
    TEST_ASSERT_FALSE(parseDateTime("2025-01-01 24:00:00", dt));
    TEST_ASSERT_FALSE(parseDateTime("20x5-01-01 00:00:00", dt));
}

void test_add_seconds_rolls_over_month_year_and_leap_day() {
    DateTime dt;
    parseDateTime("2024-02-28 23:59:30", dt);
    DateTime a = addSeconds(dt, 40);
    TEST_ASSERT_EQUAL(29, a.day);
    TEST_ASSERT_EQUAL(2, a.month);
    TEST_ASSERT_EQUAL(0, a.hour);
    TEST_ASSERT_EQUAL(10, a.second);

    parseDateTime("2025-12-31 23:00:00", dt);
    DateTime b = addSeconds(dt, 3600 + 86400 * 31);
    TEST_ASSERT_EQUAL(2026, b.year);
    TEST_ASSERT_EQUAL(2, b.month);
    TEST_ASSERT_EQUAL(1, b.day);
    TEST_ASSERT_EQUAL(0, b.hour);
}

void test_soft_clock_runs_from_sync_point() {
    SoftClock clk;
    TEST_ASSERT_FALSE(clk.synced());
    DateTime dt;
    parseDateTime("2025-06-01 10:00:00", dt);
    clk.sync(dt, 5000);
    DateTime now = clk.now(5000 + 125000);  // +125 s
    TEST_ASSERT_TRUE(clk.synced());
    TEST_ASSERT_EQUAL(10, now.hour);
    TEST_ASSERT_EQUAL(2, now.minute);
    TEST_ASSERT_EQUAL(5, now.second);
}

// ── Fall detection ───────────────────────────────────────────────────────────

void test_fall_freefall_then_impact_raises_alert() {
    FallDetector fd;
    TEST_ASSERT_FALSE(fd.update(1.0f, 0));
    TEST_ASSERT_FALSE(fd.update(0.2f, 100));  // free fall
    TEST_ASSERT_TRUE(fd.update(3.2f, 300));   // impact within window
    TEST_ASSERT_TRUE(fd.alert());
    fd.update(1.0f, 300 + 5001);              // alert expires
    TEST_ASSERT_FALSE(fd.alert());
}

void test_fall_impact_too_late_is_ignored() {
    FallDetector fd;
    fd.update(0.2f, 0);
    TEST_ASSERT_FALSE(fd.update(3.2f, 900));
    TEST_ASSERT_FALSE(fd.alert());
}

void test_fall_impact_without_freefall_is_ignored() {
    FallDetector fd;
    TEST_ASSERT_FALSE(fd.update(3.2f, 0));
    TEST_ASSERT_FALSE(fd.alert());
}

void test_fall_manual_clear_and_set() {
    FallDetector fd;
    fd.raise(10);
    TEST_ASSERT_TRUE(fd.alert());
    fd.clear();
    TEST_ASSERT_FALSE(fd.alert());
}

// ── BPM history ──────────────────────────────────────────────────────────────

void test_history_ring_and_min_max() {
    BpmHistory h;
    TEST_ASSERT_EQUAL(0, (int)h.count());
    TEST_ASSERT_FALSE(h.hasMinMax());
    for (int i = 0; i < 35; ++i) h.push(60 + i);
    TEST_ASSERT_EQUAL((int)BpmHistory::kSize, (int)h.count());
    TEST_ASSERT_EQUAL(65, h.at(0));   // oldest kept
    TEST_ASSERT_EQUAL(94, h.at(29));  // newest
    TEST_ASSERT_EQUAL(60, h.min());
    TEST_ASSERT_EQUAL(94, h.max());
}

// ── Measurement session ──────────────────────────────────────────────────────

namespace {

using Est = MeasurementSession::Estimate;
using Outcome = MeasurementSession::Outcome;

MeasurementSession::Config sessionConfig() {
    MeasurementSession::Config c;
    c.minDurationMs = 20000;
    c.timeoutMs = 45000;
    c.minEstimates = 8;
    c.minSpo2 = 5;
    return c;
}

Est hr(float bpm, bool moving = false) {
    Est e;
    e.bpm = bpm;
    e.reliable = true;
    e.moving = moving;
    return e;
}

Est oxy(float bpm, float spo2, float pi, bool moving = false) {
    Est e = hr(bpm, moving);
    e.spo2 = spo2;
    e.spo2Fresh = true;
    e.pi = pi;
    return e;
}

}  // namespace

void test_measurement_median_of_still_reliable_estimates() {
    MeasurementSession m(sessionConfig());
    m.start(1000, false);
    TEST_ASSERT_EQUAL(MeasurementSession::State::Running, m.state());
    const int vals[] = {70, 71, 72, 150, 73, 72, 71, 70, 72, 40};
    for (int v : vals) m.addEstimate(hr(static_cast<float>(v)));
    Est bad = hr(200.0f);
    bad.reliable = false;
    m.addEstimate(bad);                      // not accepted by the tracker
    m.addEstimate(hr(130.0f, true));         // taken while moving
    TEST_ASSERT_EQUAL(50, m.progressPct(11000));
    m.update(21000);
    TEST_ASSERT_EQUAL(MeasurementSession::State::Done, m.state());
    TEST_ASSERT_EQUAL(Outcome::Ok, m.result().outcome);
    TEST_ASSERT_EQUAL(72, m.result().bpm);
    TEST_ASSERT_EQUAL(0, m.result().spo2);
}

void test_measurement_movement_pauses_progress() {
    MeasurementSession m(sessionConfig());
    m.start(0, false);
    uint32_t t = 0;
    for (int i = 0; i < 5; ++i) m.addEstimate(hr(70.0f));
    for (int i = 0; i < 20; ++i) {
        m.addEstimate(hr(95.0f, true));
        m.update(t += 1000);
    }
    TEST_ASSERT_TRUE(m.moving());
    TEST_ASSERT_EQUAL(MeasurementSession::State::Running, m.state());  // 20 s, only 5 still
    TEST_ASSERT_EQUAL(62, m.progressPct(t));
    for (int i = 0; i < 3; ++i) {
        m.addEstimate(hr(71.0f));
        m.update(t += 1000);
    }
    TEST_ASSERT_FALSE(m.moving());
    TEST_ASSERT_EQUAL(MeasurementSession::State::Done, m.state());
    TEST_ASSERT_EQUAL(Outcome::Ok, m.result().outcome);
    TEST_ASSERT_EQUAL(70, m.result().bpm);
}

void test_measurement_fails_with_motion_when_never_still() {
    MeasurementSession m(sessionConfig());
    m.start(0, false);
    for (uint32_t t = 1000; t <= 45000; t += 1000) {
        m.addEstimate(hr(110.0f, true));
        m.update(t);
    }
    TEST_ASSERT_EQUAL(MeasurementSession::State::Done, m.state());
    TEST_ASSERT_EQUAL(Outcome::Motion, m.result().outcome);
    TEST_ASSERT_EQUAL(0, m.result().bpm);
}

void test_measurement_fails_without_signal() {
    MeasurementSession m(sessionConfig());
    m.start(0, false);
    Est none;  // still, but no reliable estimate
    for (uint32_t t = 1000; t <= 45000; t += 1000) {
        m.addEstimate(none);
        m.update(t);
    }
    TEST_ASSERT_EQUAL(Outcome::NoSignal, m.result().outcome);
}

void test_measurement_reports_spo2_and_pi_medians() {
    MeasurementSession m(sessionConfig());
    m.start(0, true);
    const float spo2[] = {97.4f, 98.2f, 99.0f, 98.0f, 97.9f, 98.4f, 98.1f, 98.3f};
    const float pi[] = {0.8f, 0.9f, 1.0f, 0.9f, 0.7f, 0.9f, 1.1f, 0.9f};
    for (int i = 0; i < 8; ++i) m.addEstimate(oxy(66.0f, spo2[i], pi[i]));
    m.addEstimate(oxy(66.0f, 88.0f, 0.2f, true));  // moving: ignored
    m.update(20000);
    TEST_ASSERT_EQUAL(Outcome::Ok, m.result().outcome);
    TEST_ASSERT_EQUAL(66, m.result().bpm);
    TEST_ASSERT_EQUAL(98, m.result().spo2);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.9f, m.result().pi);
}

void test_measurement_waits_for_spo2_when_expected() {
    MeasurementSession m(sessionConfig());
    m.start(0, true);
    for (int i = 0; i < 10; ++i) m.addEstimate(hr(66.0f));  // SpO2 not settled yet
    m.update(20000);
    TEST_ASSERT_EQUAL(MeasurementSession::State::Running, m.state());
    for (int i = 0; i < 5; ++i) m.addEstimate(oxy(66.0f, 98.0f, 0.9f));
    m.update(25000);
    TEST_ASSERT_EQUAL(MeasurementSession::State::Done, m.state());
    TEST_ASSERT_EQUAL(98, m.result().spo2);
}

void test_measurement_without_enough_spo2_still_reports_heart_rate() {
    MeasurementSession m(sessionConfig());
    m.start(0, true);
    for (int i = 0; i < 10; ++i) m.addEstimate(hr(66.0f));
    m.addEstimate(oxy(66.0f, 98.0f, 0.9f));  // a single SpO2 value is not a result
    m.update(45000);
    TEST_ASSERT_EQUAL(Outcome::Ok, m.result().outcome);
    TEST_ASSERT_EQUAL(66, m.result().bpm);
    TEST_ASSERT_EQUAL(0, m.result().spo2);
}

void test_measurement_cancel() {
    MeasurementSession m(sessionConfig());
    m.start(0, false);
    m.cancel();
    TEST_ASSERT_EQUAL(MeasurementSession::State::Idle, m.state());
}

// ── Sensor health ────────────────────────────────────────────────────────────

SensorHealthConfig streamingConfig() {
    SensorHealthConfig c;
    c.maxErrors = 5;
    c.maxSilentMs = 1000;
    c.retryMs = 1000;
    return c;
}

void test_health_failed_init_retries_on_schedule() {
    SensorHealth h(streamingConfig());
    TEST_ASSERT_FALSE(h.ok());
    TEST_ASSERT_TRUE(h.retryDue(0));  // never initialised: try at once
    h.onInit(false, 100);
    TEST_ASSERT_FALSE(h.ok());
    TEST_ASSERT_FALSE(h.retryDue(1099));
    TEST_ASSERT_TRUE(h.retryDue(1100));
    h.onInit(true, 1100);
    TEST_ASSERT_TRUE(h.ok());
    TEST_ASSERT_FALSE(h.retryDue(5000));
    TEST_ASSERT_EQUAL_UINT32(0, h.losses());  // never had it: not a loss
}

void test_health_consecutive_bus_errors_lose_the_sensor() {
    SensorHealth h(streamingConfig());
    h.onInit(true, 0);
    for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL(SensorHealth::Event::None, h.onRead(false, 0, 20 * i));
    TEST_ASSERT_TRUE(h.ok());
    TEST_ASSERT_EQUAL(SensorHealth::Event::Lost, h.onRead(false, 0, 80));
    TEST_ASSERT_FALSE(h.ok());
    TEST_ASSERT_EQUAL(SensorHealth::Loss::BusErrors, h.lastLoss());
    TEST_ASSERT_EQUAL_UINT32(1, h.losses());
    TEST_ASSERT_EQUAL_UINT32(5, h.errors());
    TEST_ASSERT_TRUE(h.retryDue(80));  // first recovery attempt right away
}

void test_health_isolated_errors_are_tolerated() {
    SensorHealth h(streamingConfig());
    h.onInit(true, 0);
    for (int i = 0; i < 100; ++i) {
        const bool ok = i % 3 != 0;  // one error in three, never 5 in a row
        TEST_ASSERT_EQUAL(SensorHealth::Event::None, h.onRead(ok, ok ? 1 : 0, 20 * i));
    }
    TEST_ASSERT_TRUE(h.ok());
    TEST_ASSERT_EQUAL_UINT32(34, h.errors());
}

void test_health_silent_streaming_sensor_is_lost() {
    // A supply glitch resets the MAX30102: it still answers, but sends no data.
    SensorHealth h(streamingConfig());
    h.onInit(true, 0);
    TEST_ASSERT_EQUAL(SensorHealth::Event::None, h.onRead(true, 2, 500));
    TEST_ASSERT_EQUAL(SensorHealth::Event::None, h.onRead(true, 0, 1499));
    TEST_ASSERT_EQUAL(SensorHealth::Event::Lost, h.onRead(true, 0, 1500));
    TEST_ASSERT_EQUAL(SensorHealth::Loss::NoData, h.lastLoss());
    TEST_ASSERT_EQUAL_UINT32(0, h.errors());
}

void test_health_non_streaming_sensor_never_goes_silent() {
    SensorHealthConfig c = streamingConfig();
    c.maxSilentMs = 0;
    SensorHealth h(c);
    h.onInit(true, 0);
    TEST_ASSERT_EQUAL(SensorHealth::Event::None, h.onRead(true, 0, 60000));
    TEST_ASSERT_TRUE(h.ok());
}

// A silent sensor still answers on a working bus: no bus reset, unless a
// retry has failed since - then the bus may be stuck after all.
void test_health_silent_loss_needs_no_bus_reset() {
    SensorHealth h(streamingConfig());
    h.onInit(true, 0);
    h.onRead(true, 0, 1000);
    TEST_ASSERT_EQUAL(SensorHealth::Loss::NoData, h.lastLoss());
    TEST_ASSERT_FALSE(h.busResetAdvised());
}

void test_health_failed_retry_after_silent_loss_needs_bus_reset() {
    SensorHealth h(streamingConfig());
    h.onInit(true, 0);
    h.onRead(true, 0, 1000);
    h.onInit(false, 1000);
    TEST_ASSERT_TRUE(h.busResetAdvised());
}

void test_health_bus_error_loss_needs_bus_reset() {
    SensorHealth h(streamingConfig());
    h.onInit(true, 0);
    for (int i = 0; i < 5; ++i) h.onRead(false, 0, 10 * i);
    TEST_ASSERT_TRUE(h.busResetAdvised());
}

void test_health_failed_boot_needs_bus_reset() {
    SensorHealth h(streamingConfig());
    h.onInit(false, 0);
    TEST_ASSERT_TRUE(h.busResetAdvised());
}

// After a recovery, a later silent loss starts clean.
void test_health_new_silent_loss_forgets_old_failed_retries() {
    SensorHealth h(streamingConfig());
    h.onInit(true, 0);
    h.onRead(true, 0, 1000);
    h.onInit(false, 1000);
    h.onInit(true, 2000);
    h.onRead(true, 0, 3000);
    TEST_ASSERT_FALSE(h.busResetAdvised());
}

void test_health_recovers_and_counts() {
    SensorHealth h(streamingConfig());
    h.onInit(true, 0);
    for (int i = 0; i < 5; ++i) h.onRead(false, 0, 10 + i);
    TEST_ASSERT_FALSE(h.ok());
    h.onInit(false, 20);  // first retry fails
    TEST_ASSERT_FALSE(h.retryDue(1019));
    TEST_ASSERT_TRUE(h.retryDue(1020));
    h.onInit(true, 1020);
    TEST_ASSERT_TRUE(h.ok());
    TEST_ASSERT_EQUAL_UINT32(1, h.recoveries());
    // the silence timer restarts with the new initialisation
    TEST_ASSERT_EQUAL(SensorHealth::Event::None, h.onRead(true, 0, 2000));
    TEST_ASSERT_EQUAL(SensorHealth::Event::Lost, h.onRead(true, 0, 2020));
    TEST_ASSERT_EQUAL_UINT32(2, h.losses());
}

void test_health_ignores_reads_while_lost() {
    SensorHealth h(streamingConfig());
    h.onInit(false, 0);
    TEST_ASSERT_EQUAL(SensorHealth::Event::None, h.onRead(false, 0, 10));
    TEST_ASSERT_EQUAL_UINT32(0, h.errors());
    TEST_ASSERT_EQUAL_UINT32(0, h.losses());
}

// ── Firmware trial (over-the-air update rollback) ────────────────────────────

FirmwareTrialConfig trialConfig() {
    FirmwareTrialConfig c;
    c.confirmMs = 15000;
    c.deadlineMs = 90000;
    return c;
}

void test_trial_confirms_after_a_healthy_stretch() {
    FirmwareTrial t(trialConfig());
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Pending, t.update(5000, true));
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Pending, t.update(19999, true));
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Confirm, t.update(20000, true));
}

void test_trial_unhealthy_moment_restarts_the_stretch() {
    FirmwareTrial t(trialConfig());
    t.update(1000, true);
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Pending, t.update(10000, false));
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Pending, t.update(11000, true));
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Pending, t.update(25999, true));
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Confirm, t.update(26000, true));
}

void test_trial_rolls_back_at_the_deadline() {
    FirmwareTrial t(trialConfig());
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Pending, t.update(89999, false));
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Rollback, t.update(90000, false));
}

void test_trial_stretch_cut_short_by_the_deadline_rolls_back() {
    FirmwareTrial t(trialConfig());
    t.update(80000, true);  // healthy only 10 s before the deadline
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Rollback, t.update(90000, true));
}

void test_trial_stretch_completed_at_the_deadline_confirms() {
    FirmwareTrial t(trialConfig());
    t.update(75000, true);
    TEST_ASSERT_EQUAL(FirmwareTrial::Verdict::Confirm, t.update(90000, true));
}

// ── Crash streak (boot-loop safe mode) ───────────────────────────────────────

BootRecord sameBuild(uint8_t streak) { return BootRecord{true, true, streak}; }

void test_streak_power_on_starts_from_zero() {
    TEST_ASSERT_EQUAL_UINT8(0, crashStreakAtBoot(BootRecord{false, true, 2}, false));
    TEST_ASSERT_EQUAL_UINT8(1, crashStreakAtBoot(BootRecord{false, true, 2}, true));
}

void test_streak_crash_adds_one() {
    TEST_ASSERT_EQUAL_UINT8(1, crashStreakAtBoot(sameBuild(0), true));
    TEST_ASSERT_EQUAL_UINT8(3, crashStreakAtBoot(sameBuild(2), true));
}

void test_streak_clean_reset_keeps_it() {
    TEST_ASSERT_EQUAL_UINT8(2, crashStreakAtBoot(sameBuild(2), false));
}

// The crash belonged to another build (an update, or a rollback away from it).
void test_streak_other_build_starts_from_zero() {
    TEST_ASSERT_EQUAL_UINT8(0, crashStreakAtBoot(BootRecord{true, false, 5}, true));
    TEST_ASSERT_EQUAL_UINT8(0, crashStreakAtBoot(BootRecord{true, false, 5}, false));
}

void test_streak_saturates() {
    TEST_ASSERT_EQUAL_UINT8(255, crashStreakAtBoot(sameBuild(255), true));
}

void test_safe_mode_from_the_threshold_on() {
    TEST_ASSERT_FALSE(safeModeFor(2, 3));
    TEST_ASSERT_TRUE(safeModeFor(3, 3));
    TEST_ASSERT_TRUE(safeModeFor(9, 3));
}

// Leaving safe mode: normal mode next boot, but one more crash returns to it.
void test_retry_streak_is_one_below_the_threshold() {
    const uint8_t retry = crashStreakForRetry(7, 3);
    TEST_ASSERT_EQUAL_UINT8(2, retry);
    TEST_ASSERT_FALSE(safeModeFor(retry, 3));
    TEST_ASSERT_TRUE(safeModeFor(crashStreakAtBoot(sameBuild(retry), true), 3));
}

void test_retry_leaves_a_lower_streak_alone() {
    TEST_ASSERT_EQUAL_UINT8(1, crashStreakForRetry(1, 3));
    TEST_ASSERT_EQUAL_UINT8(0, crashStreakForRetry(0, 3));
}

// ── Console line reader ──────────────────────────────────────────────────────

template <size_t N>
void feedText(LineReader<N>& r, const char* text) {
    for (const char* p = text; *p; ++p) TEST_ASSERT_EQUAL(LineReader<N>::Result::None, r.feed(*p));
}

void test_line_reader_returns_a_line_at_newline() {
    LineReader<16> r;
    feedText(r, "diag");
    TEST_ASSERT_EQUAL(LineReader<16>::Result::Line, r.feed('\n'));
    TEST_ASSERT_EQUAL_STRING("diag", r.line());
}

void test_line_reader_crlf_gives_one_line() {
    LineReader<16> r;
    feedText(r, "raw");
    TEST_ASSERT_EQUAL(LineReader<16>::Result::Line, r.feed('\r'));
    TEST_ASSERT_EQUAL_STRING("raw", r.line());
    TEST_ASSERT_EQUAL(LineReader<16>::Result::None, r.feed('\n'));  // blank line
}

void test_line_reader_longest_line_fits() {
    LineReader<8> r;
    feedText(r, "1234567");  // N - 1 characters
    TEST_ASSERT_EQUAL(LineReader<8>::Result::Line, r.feed('\n'));
    TEST_ASSERT_EQUAL_STRING("1234567", r.line());
}

void test_line_reader_drops_a_too_long_line_whole() {
    LineReader<8> r;
    feedText(r, "12345678wifi");  // its tail must not run as a command
    TEST_ASSERT_EQUAL(LineReader<8>::Result::TooLong, r.feed('\n'));
    feedText(r, "ok");
    TEST_ASSERT_EQUAL(LineReader<8>::Result::Line, r.feed('\n'));
    TEST_ASSERT_EQUAL_STRING("ok", r.line());
}

// ── Console command words ────────────────────────────────────────────────────

void test_trim_strips_both_ends() {
    char text[] = " \t ota on \t";
    TEST_ASSERT_EQUAL_STRING("ota on", trim(text));
}

void test_args_of_word_alone_is_empty() {
    char cmd[] = "ota";
    char* args = argsOf(cmd, "ota");
    TEST_ASSERT_NOT_NULL(args);
    TEST_ASSERT_EQUAL_STRING("", args);
}

void test_args_of_returns_trimmed_arguments() {
    char cmd[] = "wifi\tssid  My Home Net ";
    TEST_ASSERT_EQUAL_STRING("ssid  My Home Net", argsOf(cmd, "wifi"));
}

void test_args_of_rejects_a_longer_word() {
    char cmd[] = "otapass secret";
    TEST_ASSERT_NULL(argsOf(cmd, "ota"));
    char other[] = "wifi pass x";
    TEST_ASSERT_NULL(argsOf(other, "ota"));
}

// ── BLE pairing window ───────────────────────────────────────────────────────

constexpr uint16_t kLinkA = 1;
constexpr uint16_t kLinkB = 2;

PairingGate testGate() { return PairingGate(PairingGateConfig{120000, 60000}); }

void test_pairing_closed_until_opened() {
    PairingGate g = testGate();
    uint16_t link = 0;
    TEST_ASSERT_FALSE(g.isOpen(1000));
    TEST_ASSERT_EQUAL_UINT32(0, g.remainingMs(1000));
    TEST_ASSERT_FALSE(g.admit(kLinkA, 1000));
    TEST_ASSERT_FALSE(g.prompting(1000, link));
}

void test_pairing_window_counts_down_and_closes() {
    PairingGate g = testGate();
    g.open(5000);
    TEST_ASSERT_TRUE(g.isOpen(5000));
    TEST_ASSERT_EQUAL_UINT32(90000, g.remainingMs(35000));
    TEST_ASSERT_TRUE(g.isOpen(124999));
    TEST_ASSERT_FALSE(g.isOpen(125000));
    TEST_ASSERT_EQUAL_UINT32(0, g.remainingMs(125000));
    TEST_ASSERT_FALSE(g.admit(kLinkA, 125000));
}

void test_pairing_window_survives_millis_wraparound() {
    PairingGate g = testGate();
    g.open(0xFFFFFF00u);
    TEST_ASSERT_TRUE(g.isOpen(0x100));
    TEST_ASSERT_EQUAL_UINT32(120000 - 0x200, g.remainingMs(0x100));
}

// millis() wraps every 49.7 days: an expired window or a passkey whose
// pairing never reported an end must not come back then.
void test_pairing_expired_window_stays_closed_after_wraparound() {
    PairingGate g = testGate();
    g.open(0);
    TEST_ASSERT_TRUE(g.admit(kLinkA, 1000));
    uint16_t link = 0;
    TEST_ASSERT_FALSE(g.isOpen(130000));
    TEST_ASSERT_FALSE(g.prompting(130000, link));
    TEST_ASSERT_FALSE(g.isOpen(5000));  // 2^32 ms later, wrapped
    TEST_ASSERT_FALSE(g.prompting(5000, link));
    TEST_ASSERT_EQUAL_UINT32(0, g.remainingMs(5000));
}

// The caller's clock reading may be a few ms older than a stamp taken on
// another task meanwhile: that must not look like a whole wrapped-around
// period (the window and the passkey would be gone at once).
void test_pairing_stamp_slightly_ahead_of_the_clock_keeps_state() {
    PairingGate g = testGate();
    g.open(10002);
    TEST_ASSERT_TRUE(g.isOpen(10000));
    TEST_ASSERT_EQUAL_UINT32(120000, g.remainingMs(10000));
    TEST_ASSERT_TRUE(g.isOpen(10200));
    PairingGate h = testGate();
    h.open(5000);
    TEST_ASSERT_TRUE(h.admit(kLinkA, 10003));
    uint16_t link = 0;
    TEST_ASSERT_TRUE(h.prompting(10000, link));
    TEST_ASSERT_EQUAL_UINT16(kLinkA, link);
    TEST_ASSERT_TRUE(h.prompting(10200, link));
}

void test_pairing_admits_one_link_at_a_time() {
    PairingGate g = testGate();
    g.open(0);
    TEST_ASSERT_TRUE(g.admit(kLinkA, 1000));
    uint16_t link = 0;
    TEST_ASSERT_TRUE(g.prompting(1000, link));
    TEST_ASSERT_EQUAL_UINT16(kLinkA, link);
    TEST_ASSERT_FALSE(g.admit(kLinkB, 2000));  // A's passkey is on the screen
    g.ended(kLinkA, false);                    // wrong passkey, or cancelled
    TEST_ASSERT_FALSE(g.prompting(2000, link));
    TEST_ASSERT_TRUE(g.isOpen(2000));          // the owner may try again
    TEST_ASSERT_TRUE(g.admit(kLinkB, 3000));
}

void test_pairing_success_closes_the_window() {
    PairingGate g = testGate();
    g.open(0);
    TEST_ASSERT_TRUE(g.admit(kLinkA, 1000));
    g.ended(kLinkA, true);
    uint16_t link = 0;
    TEST_ASSERT_FALSE(g.prompting(1000, link));
    TEST_ASSERT_FALSE(g.isOpen(1000));
}

// A paired device reconnecting (encrypted with its stored key) is not the
// pairing the owner opened the window for.
void test_pairing_other_link_ending_changes_nothing() {
    PairingGate g = testGate();
    g.open(0);
    TEST_ASSERT_TRUE(g.admit(kLinkA, 1000));
    g.ended(kLinkB, true);
    uint16_t link = 0;
    TEST_ASSERT_TRUE(g.isOpen(2000));
    TEST_ASSERT_TRUE(g.prompting(2000, link));
    TEST_ASSERT_EQUAL_UINT16(kLinkA, link);
}

void test_pairing_prompt_outlives_the_window_but_not_its_limit() {
    PairingGate g = testGate();
    g.open(0);
    TEST_ASSERT_TRUE(g.admit(kLinkA, 110000));
    uint16_t link = 0;
    TEST_ASSERT_TRUE(g.prompting(130000, link));  // window closed at 120 s
    TEST_ASSERT_FALSE(g.prompting(170000, link));  // 60 s without an end
}

void test_pairing_stale_prompt_frees_the_screen() {
    PairingGate g = testGate();
    g.open(0);
    TEST_ASSERT_TRUE(g.admit(kLinkA, 0));
    TEST_ASSERT_FALSE(g.admit(kLinkB, 59999));
    TEST_ASSERT_TRUE(g.admit(kLinkB, 60000));
}

void test_pairing_close_returns_the_pairing_link() {
    PairingGate g = testGate();
    TEST_ASSERT_EQUAL_UINT16(PairingGate::kNoLink, g.close());
    g.open(0);
    TEST_ASSERT_TRUE(g.admit(kLinkA, 1000));
    TEST_ASSERT_EQUAL_UINT16(kLinkA, g.close());
    uint16_t link = 0;
    TEST_ASSERT_FALSE(g.isOpen(1000));
    TEST_ASSERT_FALSE(g.prompting(1000, link));
}

// ── Button press classifier ──────────────────────────────────────────────────

using Press = PressClassifier::Press;

void test_press_tap_between_polls_is_short() {
    PressClassifier p(3000);
    TEST_ASSERT_EQUAL(Press::Short, p.update(true, false, 100));
    TEST_ASSERT_EQUAL(Press::None, p.update(false, false, 300));
}

void test_press_short_reported_at_release() {
    PressClassifier p(3000);
    TEST_ASSERT_EQUAL(Press::None, p.update(true, true, 0));
    TEST_ASSERT_EQUAL(Press::None, p.update(false, true, 2999));
    TEST_ASSERT_EQUAL(Press::Short, p.update(false, false, 3100));
}

void test_press_long_reported_once_while_held() {
    PressClassifier p(3000);
    TEST_ASSERT_EQUAL(Press::None, p.update(true, true, 1000));
    TEST_ASSERT_EQUAL(Press::Long, p.update(false, true, 4000));
    TEST_ASSERT_EQUAL(Press::None, p.update(false, true, 9000));
    TEST_ASSERT_EQUAL(Press::None, p.update(false, false, 9200));  // release: nothing more
    TEST_ASSERT_EQUAL(Press::Short, p.update(true, false, 9400));  // next press is new
}

void test_press_held_without_an_edge_is_ignored() {
    PressClassifier p(3000);
    TEST_ASSERT_EQUAL(Press::None, p.update(false, true, 0));
    TEST_ASSERT_EQUAL(Press::None, p.update(false, true, 5000));
    TEST_ASSERT_EQUAL(Press::None, p.update(false, false, 5200));
}

// ── Pairing passkey ──────────────────────────────────────────────────────────

const uint32_t* g_draws = nullptr;
uint32_t nextDraw() { return *g_draws++; }

uint32_t passkeyFrom(const uint32_t* draws) {
    g_draws = draws;
    return drawPasskey(nextDraw);
}

void test_passkey_is_the_draw_modulo_a_million() {
    const uint32_t draws[] = {1234567};
    TEST_ASSERT_EQUAL_UINT32(234567, passkeyFrom(draws));
    const uint32_t small[] = {42};
    TEST_ASSERT_EQUAL_UINT32(42, passkeyFrom(small));
}

void test_passkey_discards_draws_above_the_last_full_million() {
    const uint32_t draws[] = {0xFFFFFFFFu, 4294000000u, 4293999999u};
    TEST_ASSERT_EQUAL_UINT32(999999, passkeyFrom(draws));
    TEST_ASSERT_EQUAL_PTR(draws + 3, g_draws);  // both high draws were used up
}

// ── Unsecured BLE links ──────────────────────────────────────────────────────

void test_unsecured_link_overdue_after_timeout_reported_first_once() {
    UnsecuredLinks u;
    UnsecuredLinks::Overdue out[UnsecuredLinks::kCapacity];
    const uint16_t links[] = {kLinkA};
    TEST_ASSERT_EQUAL_size_t(0, u.update(links, 1, 1000, 60000, out));
    TEST_ASSERT_EQUAL_size_t(0, u.update(links, 1, 60999, 60000, out));
    TEST_ASSERT_EQUAL_size_t(1, u.update(links, 1, 61000, 60000, out));
    TEST_ASSERT_EQUAL_UINT16(kLinkA, out[0].link);
    TEST_ASSERT_TRUE(out[0].first);
    TEST_ASSERT_EQUAL_size_t(1, u.update(links, 1, 62000, 60000, out));  // still connected
    TEST_ASSERT_FALSE(out[0].first);
}

void test_unsecured_link_secured_is_forgotten() {
    UnsecuredLinks u;
    UnsecuredLinks::Overdue out[UnsecuredLinks::kCapacity];
    const uint16_t links[] = {kLinkA, kLinkB};
    u.update(links, 2, 0, 60000, out);
    u.update(links + 1, 1, 30000, 60000, out);  // A secured
    TEST_ASSERT_EQUAL_size_t(1, u.update(links, 2, 60000, 60000, out));
    TEST_ASSERT_EQUAL_UINT16(kLinkB, out[0].link);  // A's timer started over
}

void test_unsecured_link_dropped_handle_reused_starts_over() {
    UnsecuredLinks u;
    UnsecuredLinks::Overdue out[UnsecuredLinks::kCapacity];
    const uint16_t links[] = {kLinkA};
    u.update(links, 1, 0, 60000, out);
    u.forget(kLinkA);  // dropped; a new connection got the same handle
    u.update(links, 1, 59000, 60000, out);
    TEST_ASSERT_EQUAL_size_t(0, u.update(links, 1, 60000, 60000, out));
    TEST_ASSERT_EQUAL_size_t(1, u.update(links, 1, 119000, 60000, out));
}

void test_unsecured_links_beyond_capacity_ignored() {
    UnsecuredLinks u;
    UnsecuredLinks::Overdue out[UnsecuredLinks::kCapacity];
    const uint16_t links[] = {1, 2, 3, 4, 5};
    u.update(links, 5, 0, 1000, out);
    TEST_ASSERT_EQUAL_size_t(UnsecuredLinks::kCapacity, u.update(links, 5, 1000, 1000, out));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_parse_valid_datetime);
    RUN_TEST(test_parse_rejects_bad_input);
    RUN_TEST(test_add_seconds_rolls_over_month_year_and_leap_day);
    RUN_TEST(test_soft_clock_runs_from_sync_point);
    RUN_TEST(test_fall_freefall_then_impact_raises_alert);
    RUN_TEST(test_fall_impact_too_late_is_ignored);
    RUN_TEST(test_fall_impact_without_freefall_is_ignored);
    RUN_TEST(test_fall_manual_clear_and_set);
    RUN_TEST(test_history_ring_and_min_max);
    RUN_TEST(test_measurement_median_of_still_reliable_estimates);
    RUN_TEST(test_measurement_movement_pauses_progress);
    RUN_TEST(test_measurement_fails_with_motion_when_never_still);
    RUN_TEST(test_measurement_fails_without_signal);
    RUN_TEST(test_measurement_reports_spo2_and_pi_medians);
    RUN_TEST(test_measurement_waits_for_spo2_when_expected);
    RUN_TEST(test_measurement_without_enough_spo2_still_reports_heart_rate);
    RUN_TEST(test_measurement_cancel);
    RUN_TEST(test_health_failed_init_retries_on_schedule);
    RUN_TEST(test_health_consecutive_bus_errors_lose_the_sensor);
    RUN_TEST(test_health_isolated_errors_are_tolerated);
    RUN_TEST(test_health_silent_streaming_sensor_is_lost);
    RUN_TEST(test_health_non_streaming_sensor_never_goes_silent);
    RUN_TEST(test_health_silent_loss_needs_no_bus_reset);
    RUN_TEST(test_health_failed_retry_after_silent_loss_needs_bus_reset);
    RUN_TEST(test_health_bus_error_loss_needs_bus_reset);
    RUN_TEST(test_health_failed_boot_needs_bus_reset);
    RUN_TEST(test_health_new_silent_loss_forgets_old_failed_retries);
    RUN_TEST(test_health_recovers_and_counts);
    RUN_TEST(test_health_ignores_reads_while_lost);
    RUN_TEST(test_trial_confirms_after_a_healthy_stretch);
    RUN_TEST(test_trial_unhealthy_moment_restarts_the_stretch);
    RUN_TEST(test_trial_rolls_back_at_the_deadline);
    RUN_TEST(test_trial_stretch_cut_short_by_the_deadline_rolls_back);
    RUN_TEST(test_trial_stretch_completed_at_the_deadline_confirms);
    RUN_TEST(test_streak_power_on_starts_from_zero);
    RUN_TEST(test_streak_crash_adds_one);
    RUN_TEST(test_streak_clean_reset_keeps_it);
    RUN_TEST(test_streak_other_build_starts_from_zero);
    RUN_TEST(test_streak_saturates);
    RUN_TEST(test_safe_mode_from_the_threshold_on);
    RUN_TEST(test_retry_streak_is_one_below_the_threshold);
    RUN_TEST(test_retry_leaves_a_lower_streak_alone);
    RUN_TEST(test_line_reader_returns_a_line_at_newline);
    RUN_TEST(test_line_reader_crlf_gives_one_line);
    RUN_TEST(test_line_reader_longest_line_fits);
    RUN_TEST(test_line_reader_drops_a_too_long_line_whole);
    RUN_TEST(test_trim_strips_both_ends);
    RUN_TEST(test_args_of_word_alone_is_empty);
    RUN_TEST(test_args_of_returns_trimmed_arguments);
    RUN_TEST(test_args_of_rejects_a_longer_word);
    RUN_TEST(test_pairing_closed_until_opened);
    RUN_TEST(test_pairing_window_counts_down_and_closes);
    RUN_TEST(test_pairing_window_survives_millis_wraparound);
    RUN_TEST(test_pairing_expired_window_stays_closed_after_wraparound);
    RUN_TEST(test_pairing_stamp_slightly_ahead_of_the_clock_keeps_state);
    RUN_TEST(test_pairing_admits_one_link_at_a_time);
    RUN_TEST(test_pairing_success_closes_the_window);
    RUN_TEST(test_pairing_other_link_ending_changes_nothing);
    RUN_TEST(test_pairing_prompt_outlives_the_window_but_not_its_limit);
    RUN_TEST(test_pairing_stale_prompt_frees_the_screen);
    RUN_TEST(test_pairing_close_returns_the_pairing_link);
    RUN_TEST(test_press_tap_between_polls_is_short);
    RUN_TEST(test_press_short_reported_at_release);
    RUN_TEST(test_press_long_reported_once_while_held);
    RUN_TEST(test_press_held_without_an_edge_is_ignored);
    RUN_TEST(test_passkey_is_the_draw_modulo_a_million);
    RUN_TEST(test_passkey_discards_draws_above_the_last_full_million);
    RUN_TEST(test_unsecured_link_overdue_after_timeout_reported_first_once);
    RUN_TEST(test_unsecured_link_secured_is_forgotten);
    RUN_TEST(test_unsecured_link_dropped_handle_reused_starts_over);
    RUN_TEST(test_unsecured_links_beyond_capacity_ignored);
    return UNITY_END();
}
