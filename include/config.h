// Board wiring, sensor settings and timing for the ESP32-C3 smartwatch.
#pragma once

#include <cstdint>

#define FW_VERSION "2.6.0"

namespace cfg {

// ── I2C bus (OLED 0x3C, MAX30102 0x57, MPU6050 0x68 share it) ────────────────
constexpr int kI2cSda = 8;
constexpr int kI2cScl = 9;
constexpr uint32_t kI2cClockHz = 400000;
constexpr uint16_t kI2cTimeoutMs = 20;

// ── Buttons: internal pull-up, active LOW ───────────────────────────────────
constexpr int kBtnSwitchPin = 10;   // BTN1: next layout
constexpr int kBtnConfirmPin = 3;   // BTN2: measure / confirm
constexpr uint32_t kBtnDebounceMs = 250;
// Held this long: BTN1 opens BLE pairing, BTN2 starts WiFi maintenance mode.
// Short presses act on release.
constexpr uint32_t kBtnLongPressMs = 3000;

// ── OLED SSD1306 ─────────────────────────────────────────────────────────────
constexpr uint8_t kOledAddr = 0x3C;
constexpr int kOledWidth = 128;
constexpr int kOledHeight = 64;
constexpr int kNumLayouts = 3;
// Its configuration is sent again this often: a supply or bus glitch that
// resets or confuses the controller blanks the screen for at most this long.
constexpr uint32_t kOledRefreshMs = 1000;

// ── MPU6050 ──────────────────────────────────────────────────────────────────
constexpr uint8_t kMpuAddr = 0x68;
constexpr uint32_t kImuPeriodMs = 25;   // 40 Hz
constexpr int kImuBleBatch = 8;          // magnitudes per BLE notification

// ── MAX30102 ─────────────────────────────────────────────────────────────────
// Output rate = ADC rate / FIFO averaging = 400 / 8 = 50 Hz. Averaging 8
// conversions per sample lowers the noise floor by sqrt(2) vs. 200/4, which
// matters on the wrist where the pulse is only ~0.05-0.3 % of DC.
constexpr uint8_t kPpgLedInit = 0x7F;   // ~25 mA, used while searching for skin
constexpr int kPpgAdcSampleRate = 400;
constexpr int kPpgFifoAverage = 8;
constexpr float kPpgOutputHz = static_cast<float>(kPpgAdcSampleRate) / kPpgFifoAverage;
constexpr int kPpgPulseWidthUs = 411;   // 18-bit resolution
constexpr int kPpgAdcRangeNa = 16384;
constexpr int kPpgLedModeRedIr = 2;
constexpr uint32_t kPpgTaskPeriodMs = 20;
constexpr uint32_t kPpgAgcPeriodMs = 100;
constexpr uint32_t kPpgRateWindowMs = 10000;  // measure true sensor rate over 10 s

// LED AGC targets (18-bit counts, full scale 262143). The pulse grows with LED
// current while ambient/electronic noise does not, so IR runs bright. Red is
// held near 0.3 x IR: the dorsal-wrist pulse has R up to ~1.85, so IR-Red
// still keeps DCir - R*DCred >= 45 % of the IR pulse (at 0.5 x IR: < 10 %).
constexpr float kAgcIrTarget = 185000.0f;
constexpr float kAgcIrLow = 150000.0f;
constexpr float kAgcIrHigh = 220000.0f;
constexpr float kAgcRedTarget = 55000.0f;
constexpr float kAgcRedLow = 42000.0f;
constexpr float kAgcRedHigh = 68000.0f;
constexpr float kAgcSaturation = 245000.0f;

// ── Vitals / UI timing ───────────────────────────────────────────────────────
constexpr uint32_t kHistoryIntervalMs = 30000;
// Spot measurement: at least 20 s and 8 still heart-rate estimates (finger:
// also 5 SpO2 values); moving pauses it, and it gives up after 45 s.
constexpr uint32_t kMeasureDurationMs = 20000;
constexpr uint32_t kMeasureTimeoutMs = 45000;
constexpr uint32_t kMeasureMinEstimates = 8;
constexpr uint32_t kMeasureMinSpo2 = 5;
constexpr uint32_t kHealthBlePeriodMs = 1000;
constexpr uint32_t kUiPeriodMs = 200;

// ── BLE ──────────────────────────────────────────────────────────────────────
constexpr char kBleName[] = "ESP32-SmartWatch_TE";
constexpr char kServiceUuid[] = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
constexpr char kCharMpuUuid[] = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
constexpr char kCharHealthUuid[] = "beb5483e-36e1-4688-b7f5-ea07361b26aa";
constexpr char kCharCommandUuid[] = "beb5483e-36e1-4688-b7f5-ea07361b26a9";
constexpr char kCharDatetimeUuid[] = "beb5483e-36e1-4688-b7f5-ea07361b26ab";
constexpr uint16_t kBleMtu = 247;    // ATT MTU: console notifications carry up to 244 bytes
constexpr int kBleMaxClients = 2;    // e.g. the phone app and a laptop console at once
constexpr uint32_t kBleCheckMs = 1000;  // host liveness probe, advertising check
// A link must be secured (paired, or a bonded device encrypting) this soon.
constexpr uint32_t kBleAuthTimeoutMs = 60000;
// New devices may pair this long after BTN1 is held (comm/ble_security.h).
constexpr uint32_t kBlePairWindowMs = 120000;
// A passkey stays on the screen at most this long; its pairing normally ends
// sooner (the BLE host gives up 30 s after the last step).
constexpr uint32_t kBlePasskeyShowMs = 60000;

// BLE console: Nordic UART Service (comm/ble_console.h)
constexpr char kConsoleServiceUuid[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char kConsoleRxUuid[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";  // laptop -> watch
constexpr char kConsoleTxUuid[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";  // watch -> laptop

// ── WiFi maintenance mode: firmware upload over the air (comm/wifi_ota.h) ────
constexpr char kOtaHostname[] = "smartwatch";  // mDNS: smartwatch.local
constexpr uint16_t kOtaPort = 3232;             // espota / ArduinoOTA default
constexpr uint32_t kOtaIdleOffMs = 10 * 60 * 1000;  // WiFi off after 10 min without an upload
constexpr uint32_t kWifiConnectTimeoutMs = 20000;
constexpr uint32_t kOtaTrialConfirmMs = 15000;   // new firmware: healthy this long ...
constexpr uint32_t kOtaTrialDeadlineMs = 90000;  // ... within this time after boot, or rollback

// ── Boot-loop safe mode (debug/diag.h) ───────────────────────────────────────
// This many crashes or watchdog resets in a row, each before the firmware has
// run kStableRunMs, start safe mode: no sensors, only the consoles and WiFi
// maintenance mode for a firmware update. Normal mode is tried again after
// kSafeModeRetryMs.
constexpr uint8_t kSafeModeCrashes = 3;
constexpr uint32_t kStableRunMs = 60000;
constexpr uint32_t kSafeModeRetryMs = 10 * 60 * 1000;

// ── FreeRTOS tasks (stack in bytes) ──────────────────────────────────────────
constexpr uint32_t kPpgTaskStack = 6144;
constexpr uint32_t kImuTaskStack = 4096;
constexpr uint32_t kUiTaskStack = 4096;
constexpr uint32_t kBleConsoleTaskStack = 3072;
constexpr uint32_t kOtaTaskStack = 8192;  // ends inside Update.end() / image verify
constexpr unsigned kPpgTaskPrio = 3;
constexpr unsigned kImuTaskPrio = 2;
constexpr unsigned kUiTaskPrio = 1;
constexpr unsigned kBleConsoleTaskPrio = 1;
constexpr unsigned kOtaTaskPrio = 1;

}  // namespace cfg
