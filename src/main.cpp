// ESP32-C3 SmartWatch — boot and wiring. Application logic lives in:
//   lib/ppg         signal processing (heart rate, SpO2, AGC) — unit tested
//   lib/watch_core  clock, fall detection, history, measurement — unit tested
//   src/drivers     I2C bus, MAX30102, MPU6050, buttons
//   src/comm        BLE service and console, WiFi maintenance mode (OTA upload)
//   src/ui          OLED layouts
//   src/tasks       FreeRTOS tasks (ppg, imu, ui)
//   src/debug       console (USB + BLE) / raw data streaming, reset diagnostics,
//                   watchdogs and boot-loop safe mode
//   src/settings    persisted user settings (measurement site)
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
#include "drivers/i2c_bus.h"
#include "drivers/max30102.h"
#include "drivers/mpu6050.h"
#include "settings/settings.h"
#include "tasks/tasks.h"
#include "ui/display.h"

namespace {

constexpr uint32_t kUsbWaitMs = 2000;
constexpr uint32_t kSerialTxTimeoutMs = 20;
constexpr uint32_t kErrorScreenMs = 2000;
constexpr uint32_t kSensorBusLockMs = 200;
constexpr int kSensorBootAttempts = 3;  // then the sensor's task keeps retrying
constexpr uint32_t kSafeLoopMs = 50;
constexpr uint32_t kMsPerMin = 60000;

Max30102 g_ppg;
Mpu6050 g_imu;
uint32_t g_safeSinceMs = 0;

void beginSerial() {
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
    Serial.setTxTimeoutMs(kSerialTxTimeoutMs);  // never stall tasks on a busy host
#endif
    const uint32_t t0 = millis();
    while (!Serial && millis() - t0 < kUsbWaitMs) delay(10);
}

bool startPpg() {
    for (int attempt = 1; attempt <= kSensorBootAttempts; ++attempt) {
        i2c::Guard bus(kSensorBusLockMs);
        if (!bus.ok()) continue;
        if (g_ppg.begin()) return true;
        Log.printf("[MAX30102] attempt %d failed: %s\n", attempt, g_ppg.errorText());
        diag::i2cError(diag::Dev::Ppg, g_ppg.lastError());
        i2c::recover();
    }
    return false;
}

bool startImu() {
    for (int attempt = 1; attempt <= kSensorBootAttempts; ++attempt) {
        i2c::Guard bus(kSensorBusLockMs);
        if (!bus.ok()) continue;
        if (g_imu.begin()) return true;
        Log.printf("[MPU6050] attempt %d failed\n", attempt);
        diag::i2cError(diag::Dev::Imu, g_imu.lastError());
        i2c::recover();
    }
    return false;
}

// Crash loop (debug/diag.h): only what it takes to see why and to replace the
// firmware - no sensors, no tasks. setup() stays on the task watchdog, and
// loop() feeds it.
void startSafeMode() {
    Log.println("[BOOT] SAFE MODE: sensors and tasks not started");
    diag::stage(diag::Stage::I2c);
    diag::bootBus(i2c::begin());
    buttons::begin();
    diag::stage(diag::Stage::Display);
    display::begin();
    diag::stage(diag::Stage::Ble);
    ble::begin();
    console::begin();
    ota::beginSafeMode();
    diag::stage(diag::Stage::Running);
    g_safeSinceMs = millis();
}

// Redrawn every second like a normal screen, so a glitch that wiped the OLED's
// RAM is repaired even where its status cannot be read.
void showSafeModeScreen(uint32_t now, uint32_t elapsedMs) {
    static uint32_t lastMs = 0;
    if (lastMs != 0 && now - lastMs < cfg::kOledRefreshMs) return;
    lastMs = now;
    uint32_t passkey = 0, pairingLeftMs = 0;
    if (ble_security::passkeyShown(now, passkey)) {
        display::showPasskey(passkey);
        return;
    }
    if (ble_security::pairingOpen(now, pairingLeftMs)) {
        display::showPairingOpen(pairingLeftMs);
        return;
    }
    const uint32_t leftMs = elapsedMs < cfg::kSafeModeRetryMs ? cfg::kSafeModeRetryMs - elapsedMs : 0;
    const uint32_t leftMin = (leftMs + kMsPerMin - 1) / kMsPerMin;
    char line[24];
    snprintf(line, sizeof(line), " normal again in %lum", static_cast<unsigned long>(leftMin));
    display::showMessage("SAFE MODE: crash loop", line);
}

// BTN1 held: open BLE pairing (pressed again: close it). WiFi is on already.
void safeModeButtons(uint32_t now) {
    uint32_t pairingLeftMs = 0;
    const buttons::Press press = buttons::pollSwitch(now);
    if (press == buttons::Press::Long) ble_security::openPairing(now);
    else if (press == buttons::Press::Short && ble_security::pairingOpen(now, pairingLeftMs)) ble_security::closePairing();
}

void runSafeMode() {
    diag::feedSetup();
    diag::poll();
    const uint32_t now = millis();
    safeModeButtons(now);
    console::poll();
    settings::persistPending(now);
    ble::poll(now);
    display::maintain(now);
    const uint32_t elapsed = now - g_safeSinceMs;
    showSafeModeScreen(now, elapsed);
    // A fixed firmware may be arriving: its upload ends in a reboot anyway.
    if (elapsed >= cfg::kSafeModeRetryMs && !ota::uploading()) diag::restart("safe mode: trying normal mode again");
}

}  // namespace

void setup() {
    beginSerial();
    Log.println("\n=== ESP32-C3 SmartWatch v" FW_VERSION " ===");
    diag::begin();
    ota::armTrial();  // first: its rollback deadline must cover a hang anywhere in setup()

    app::initState();
    settings::begin();
    if (diag::safeMode()) {
        startSafeMode();
        return;
    }
    diag::stage(diag::Stage::I2c);
    diag::bootBus(i2c::begin());
    i2c::scan();
    buttons::begin();
    diag::stage(diag::Stage::Display);
    display::begin();
    display::showMessage("  Booting v" FW_VERSION, nullptr);
    diag::stage(diag::Stage::Ble);
    ble::begin();

    diag::stage(diag::Stage::Sensors);
    const bool ppgOk = startPpg();
    const bool imuOk = startImu();
    // A chip that answered (wrong ID, settings not taken) is not a wiring fault.
    const bool ppgAnswered = g_ppg.lastError() == i2c::kWrongId || g_ppg.lastError() == i2c::kNotApplied;
    if (ppgOk) Log.println("[MAX30102] OK");
    else Log.printf("[MAX30102] FAILED: %s%s (retrying in background)\n", g_ppg.errorText(),
                    ppgAnswered ? "" : " - check 0x57 wiring");
    Log.println(imuOk ? "[MPU6050] OK (+-8 g)" : "[MPU6050] FAILED - retrying in background");
    app::update([&](AppState& s) {
        s.vitals.sensorOk = ppgOk;
        s.imu.ok = imuOk;
    });
    if (!ppgOk) {
        display::showMessage("MAX30102 FAIL", ppgAnswered ? "Retrying..." : "Check 0x57 wiring");
        diag::feedSetup();  // the failed sensor retries already used part of the 5 s
        delay(kErrorScreenMs);
        diag::feedSetup();
    }

    display::showMessage(" BTN1: switch layout", " BTN2: site / measure");
    diag::stage(diag::Stage::Tasks);
    console::begin();
    tasks::startAll({&g_ppg, ppgOk}, {&g_imu, imuOk});
    diag::stage(diag::Stage::Running);
    Log.println("[BOOT] Tasks running");
    ota::begin();  // after the tasks: a new firmware's trial watches them
    diag::setupDone();
}

void loop() {
    if (!diag::safeMode()) {
        vTaskDelay(pdMS_TO_TICKS(1000));  // the tasks do the work
        return;
    }
    runSafeMode();
    vTaskDelay(pdMS_TO_TICKS(kSafeLoopMs));
}
