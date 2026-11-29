// UI task: buttons, serial console and OLED refresh at 5 Hz; the soft
// watchdog and the BLE and OLED self-checks run here too.
#include <Arduino.h>

#include "app_state.h"
#include "comm/ble_security.h"
#include "comm/ble_service.h"
#include "comm/wifi_ota.h"
#include "config.h"
#include "debug/diag.h"
#include "debug/log.h"
#include "debug/serial_console.h"
#include "drivers/buttons.h"
#include "settings/settings.h"
#include "site_profile.h"
#include "tasks/tasks.h"
#include "ui/display.h"

namespace tasks {

namespace {

constexpr int kLayoutOverview = 0;
constexpr int kLayoutHeartRate = 1;
constexpr int kLayoutFall = 2;

void nextLayout() {
    int layout = 0;
    app::update([&](AppState& s) {
        s.layout = (s.layout + 1) % cfg::kNumLayouts;
        layout = s.layout;
    });
    Log.printf("[BTN] Layout -> %d\n", layout);
}

void confirm(uint32_t nowMs) {
    bool started = false, cleared = false, toggleSite = false;
    app::update([&](AppState& s) {
        if (s.layout == kLayoutOverview) {
            toggleSite = true;
        } else if (s.layout == kLayoutHeartRate &&
            s.measurement.state() != core::MeasurementSession::State::Running) {
            s.measurement.start(nowMs, settings::site() == ppg::Site::Finger);  // finger: SpO2 + PI too
            started = true;
        } else if (s.layout == kLayoutFall && s.fall.alert()) {
            s.fall.clear();
            cleared = true;
        }
    });
    if (toggleSite) settings::toggleSite();
    if (started) Log.printf("[MEAS] Started (>= %lus still)\n", cfg::kMeasureDurationMs / 1000);
    if (cleared) Log.println("[BTN] Fall alert cleared");
}

enum class Screen : uint8_t { Normal, Passkey, PairingOpen };

// BLE pairing covers the normal screen - but not a fall alert.
// value: the passkey, or the time pairing stays open.
Screen screenFor(const AppState& s, uint32_t nowMs, uint32_t& value) {
    if (s.fall.alert()) return Screen::Normal;
    if (ble_security::passkeyShown(nowMs, value)) return Screen::Passkey;
    if (ble_security::pairingOpen(nowMs, value)) return Screen::PairingOpen;
    return Screen::Normal;
}

// BTN1: next layout (while pairing is open: close it); held: open BLE pairing.
// BTN2: site / measure / clear the fall alert - not while the pairing screen
// hides what it would act on; held: WiFi maintenance mode, the way to a
// firmware update without a USB cable or a paired device.
void handleButtons(uint32_t nowMs) {
    uint32_t value = 0;
    switch (buttons::pollSwitch(nowMs)) {
        case buttons::Press::Short:
            // Closes pairing only while its screen is up (not under a fall alert).
            if (screenFor(app::snapshot(), nowMs, value) != Screen::Normal) ble_security::closePairing();
            else nextLayout();
            break;
        case buttons::Press::Long: ble_security::openPairing(nowMs); break;
        case buttons::Press::None: break;
    }
    switch (buttons::pollConfirm(nowMs)) {
        case buttons::Press::Short:
            if (screenFor(app::snapshot(), nowMs, value) == Screen::Normal) confirm(nowMs);
            break;
        case buttons::Press::Long: Log.printf("[BTN] WiFi maintenance: %s\n", ota::startName(ota::start())); break;
        case buttons::Press::None: break;
    }
}

void draw(const AppState& s, uint32_t nowMs) {
    uint32_t value = 0;
    switch (screenFor(s, nowMs, value)) {
        case Screen::Passkey: display::showPasskey(value); break;
        case Screen::PairingOpen: display::showPairingOpen(value); break;
        case Screen::Normal: display::render(s, nowMs); break;
    }
}

}  // namespace

void uiTask(void*) {
    core::MeasurementSession::State lastMeas = core::MeasurementSession::State::Idle;
    diag::watch(diag::Task::Ui);
    for (;;) {
        diag::alive(diag::Task::Ui);
        diag::poll();
        const uint32_t now = millis();
        handleButtons(now);
        console::poll();
        settings::persistPending(now);
        ble::poll(now);
        const AppState s = app::snapshot();
        if (s.measurement.state() == core::MeasurementSession::State::Done &&
            lastMeas == core::MeasurementSession::State::Running) {
            const core::MeasurementSession::Result& r = s.measurement.result();
            Log.printf("[MEAS] Done: outcome=%d HR=%ld SpO2=%ld PI=%.2f (%u estimates)\n",
                       static_cast<int>(r.outcome), static_cast<long>(r.bpm), static_cast<long>(r.spo2), r.pi,
                       static_cast<unsigned>(s.measurement.estimates()));
        }
        lastMeas = s.measurement.state();
        draw(s, now);
        display::maintain(now);
        vTaskDelay(pdMS_TO_TICKS(cfg::kUiPeriodMs));
    }
}

}  // namespace tasks
