#include "ui/display.h"

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "debug/diag.h"
#include "debug/log.h"
#include "drivers/i2c_bus.h"
#include "settings/settings.h"

namespace display {

namespace {

constexpr uint32_t kBusLockMs = 300;
constexpr uint32_t kBeatFlashMs = 150;
constexpr uint32_t kBlinkFastMs = 400;
constexpr uint32_t kBlinkSlowMs = 600;
constexpr int kChartBpmLow = 50;
constexpr int kChartBpmHigh = 150;

const uint8_t kHeartIcon[] = {0x66, 0xFF, 0xFF, 0xFF, 0x7E, 0x3C, 0x18};  // 8x7

constexpr uint8_t kCommandStream = 0x00;     // I2C control byte: commands follow
constexpr uint8_t kStatusDisplayOff = 0x40;  // status byte, D6
constexpr uint8_t kChargePumpOn = 0x14;
constexpr uint8_t kChargePumpOff = 0x10;
constexpr uint8_t kHorizontalAddressing = 0x00;
constexpr uint8_t kPageAddressing = 0x02;   // the power-on default

// What Adafruit_SSD1306::begin() sends for this panel (internal charge pump),
// without its leading "display off": sent again to a running controller it
// changes nothing visible.
const uint8_t kConfig[] = {
    SSD1306_SETDISPLAYCLOCKDIV, 0x80,
    SSD1306_SETMULTIPLEX, static_cast<uint8_t>(cfg::kOledHeight - 1),
    SSD1306_SETDISPLAYOFFSET, 0x00,
    SSD1306_SETSTARTLINE | 0x00,
    SSD1306_CHARGEPUMP, kChargePumpOn,
    SSD1306_MEMORYMODE, kHorizontalAddressing,
    SSD1306_SEGREMAP | 0x01,
    SSD1306_COMSCANDEC,
    SSD1306_SETCOMPINS, 0x12,
    SSD1306_SETCONTRAST, 0xCF,
    SSD1306_SETPRECHARGE, 0xF1,
    SSD1306_SETVCOMDETECT, 0x40,
    SSD1306_DISPLAYALLON_RESUME,
    SSD1306_NORMALDISPLAY,
    SSD1306_DEACTIVATE_SCROLL,
    SSD1306_DISPLAYON,
};

Adafruit_SSD1306 g_oled(cfg::kOledWidth, cfg::kOledHeight, &Wire, -1);
bool g_ok = false;
bool g_statusReadable = false;  // this module answers status reads (checked at boot)
bool g_lost = false;            // stopped answering
uint32_t g_lastRefreshMs = 0;

// Caller holds the bus lock.
uint8_t sendCommands(const uint8_t* cmds, size_t len) {
    Wire.beginTransmission(cfg::kOledAddr);
    Wire.write(kCommandStream);
    Wire.write(cmds, len);
    return Wire.endTransmission();
}

// Caller holds the bus lock.
bool readStatus(uint8_t& status) {
    if (Wire.requestFrom(cfg::kOledAddr, static_cast<size_t>(1)) != 1) return false;
    status = static_cast<uint8_t>(Wire.read());
    return true;
}

bool blink(uint32_t nowMs, uint32_t periodMs) { return (nowMs / periodMs) % 2 == 0; }

void hline(int y) { g_oled.drawLine(0, y, cfg::kOledWidth - 1, y, SSD1306_WHITE); }

void flush() {
    i2c::Guard bus(kBusLockMs);
    if (bus.ok()) g_oled.display();
}

void drawPageDots(int layout, int y) {
    for (int i = 0; i < cfg::kNumLayouts; ++i) {
        const int x = 103 + i * 8;
        if (i == layout) g_oled.fillCircle(x, y, 2, SSD1306_WHITE);
        else g_oled.drawCircle(x, y, 2, SSD1306_WHITE);
    }
}

void drawProgressBar(int x, int y, int w, int h, int pct) {
    pct = constrain(pct, 0, 100);
    g_oled.drawRect(x, y, w, h, SSD1306_WHITE);
    const int fill = (w - 2) * pct / 100;
    if (fill > 0) g_oled.fillRect(x + 1, y + 1, fill, h - 2, SSD1306_WHITE);
}

void drawBpmChart(const core::BpmHistory& h, int x, int y, int w, int ht) {
    g_oled.drawRect(x, y, w, ht, SSD1306_WHITE);
    if (h.count() == 0) {
        g_oled.setCursor(x + 30, y + ht / 2 - 4);
        g_oled.print("No data yet");
        return;
    }
    const float barW = static_cast<float>(w - 2) / core::BpmHistory::kSize;
    for (size_t i = 0; i < h.count(); ++i) {
        const int32_t v = h.at(i);
        if (v <= 0) continue;
        const int barH = map(constrain(v, kChartBpmLow, kChartBpmHigh), kChartBpmLow, kChartBpmHigh, 1, ht - 2);
        const int bx = x + 1 + static_cast<int>(i * barW);
        g_oled.fillRect(bx, y + ht - 1 - barH, max(1, static_cast<int>(barW)), barH, SSD1306_WHITE);
    }
}

void printValueOrDash(int32_t v) {
    if (v > 0) g_oled.print(v);
    else g_oled.print("--");
}

// "still" / "light" / blinking "MOVE!" (the PPG reading is on hold).
void drawMotion(ppg::MotionLevel m, uint32_t nowMs) {
    if (m == ppg::MotionLevel::Active) {
        if (blink(nowMs, kBlinkFastMs)) g_oled.print("MOVE!");
    } else {
        g_oled.print(ppg::motionName(m));
    }
}

void drawBleStatus(bool connected, int y) {
    g_oled.setCursor(0, y);
    g_oled.print(connected ? "BLE:Connected" : "BLE:Disconnected...");
}

// ── Layout 0: overview ───────────────────────────────────────────────────────
void renderOverview(const AppState& s, uint32_t nowMs) {
    const Vitals& v = s.vitals;
    if (s.clock.synced()) {
        const core::DateTime dt = s.clock.now(nowMs);
        g_oled.setTextSize(2);
        g_oled.setCursor(0, 0);
        g_oled.printf("%02u:%02u", dt.hour, dt.minute);
        g_oled.setTextSize(1);
        g_oled.setCursor(68, 4);
        g_oled.printf("%02u/%02u", dt.day, dt.month);
    } else {
        g_oled.setTextSize(2);
        g_oled.setCursor(0, 0);
        g_oled.print("--:--");
        g_oled.setTextSize(1);
        g_oled.setCursor(68, 4);
        g_oled.print("--/--");
    }
    drawPageDots(s.layout, 3);
    hline(17);

    g_oled.setTextSize(1);
    if (!v.sensorOk) {
        g_oled.setCursor(10, 28);
        g_oled.print("PPG sensor error");
    } else if (!v.contact) {
        const bool wrist = settings::site() == ppg::Site::Wrist;
        g_oled.setCursor(18, 24);
        g_oled.print(wrist ? "wear device on" : "place finger on");
        g_oled.setCursor(28, 34);
        g_oled.print(wrist ? "your wrist..." : "the sensor...");
    } else {
        g_oled.setCursor(0, 19);
        g_oled.print("HR");
        if (nowMs - v.lastBeatMs < kBeatFlashMs) g_oled.drawBitmap(16, 19, kHeartIcon, 8, 7, SSD1306_WHITE);
        g_oled.setCursor(30, 19);
        g_oled.print(ppg::siteName(settings::site()));  // BTN2 on this page toggles it
        g_oled.setTextSize(2);
        g_oled.setCursor(0, 27);
        printValueOrDash(v.bpm);
        g_oled.setTextSize(1);
        g_oled.setCursor(38, 35);
        g_oled.print("bpm");

        g_oled.setCursor(72, 19);
        g_oled.print("SpO2");
        if (settings::site() == ppg::Site::Wrist) {
            // No valid wrist calibration (see site_profile.h): BTN2 -> finger.
            g_oled.setCursor(72, 28);
            g_oled.print("finger");
            g_oled.setCursor(72, 36);
            g_oled.print("only");
        } else {
            g_oled.setTextSize(2);
            g_oled.setCursor(72, 27);
            printValueOrDash(v.spo2);
            g_oled.setTextSize(1);
            g_oled.setCursor(110, 35);
            g_oled.print("%");
        }
    }

    hline(44);
    g_oled.setCursor(0, 47);
    if (s.fall.alert()) {
        if (blink(nowMs, kBlinkFastMs)) g_oled.print("!FALL!");
    } else if (v.contact) {
        drawMotion(v.motion, nowMs);
    } else {
        g_oled.print("SAFE");
    }
    if (v.contact && settings::site() == ppg::Site::Finger && v.perfusionIndex > 0.0f) {
        g_oled.setCursor(42, 47);
        g_oled.printf("PI%.2f%%", v.perfusionIndex);
    }
    if (v.contact) {
        g_oled.setCursor(92, 47);
        g_oled.printf("Q:%u", v.quality);
    }
    drawBleStatus(s.bleConnected, 56);
}

// Two lines at y=44 and y=55.
void drawMeasurementResult(const core::MeasurementSession::Result& r) {
    using Outcome = core::MeasurementSession::Outcome;
    if (r.outcome == Outcome::Ok) {
        g_oled.printf("HR %ld", static_cast<long>(r.bpm));
        if (r.spo2 > 0) g_oled.printf("  SpO2 %ld%%", static_cast<long>(r.spo2));
        g_oled.setCursor(0, 55);
        if (r.spo2 > 0 && r.pi > 0.0f) g_oled.printf("PI %.2f%%", r.pi);
        else g_oled.print("[BTN2]measure again");
        return;
    }
    g_oled.print(r.outcome == Outcome::Motion ? "Moved too much" : "No clear pulse");
    g_oled.setCursor(0, 55);
    g_oled.print("[BTN2]retry, keep still");
}

// ── Layout 1: heart rate detail + timed measurement ─────────────────────────
void renderHeartRate(const AppState& s, uint32_t nowMs) {
    const Vitals& v = s.vitals;
    g_oled.setTextSize(1);
    g_oled.setCursor(0, 0);
    g_oled.print("HEART RATE");
    drawPageDots(s.layout, 3);
    hline(9);
    drawBpmChart(s.history, 0, 10, 128, 20);
    hline(31);

    g_oled.setCursor(0, 33);
    if (s.history.hasMinMax()) g_oled.printf("Min:%ld Max:%ld", static_cast<long>(s.history.min()),
                                             static_cast<long>(s.history.max()));
    else g_oled.print("Min:-- Max:--");
    if (v.contact) {
        g_oled.setCursor(92, 33);
        g_oled.printf("Q:%u", v.quality);
    }
    hline(42);

    const core::MeasurementSession& m = s.measurement;
    g_oled.setCursor(0, 44);
    switch (m.state()) {
        case core::MeasurementSession::State::Idle:
            g_oled.print("HR: ");
            if (v.contact && v.bpm > 0) g_oled.printf("%ld BPM", static_cast<long>(v.bpm));
            else if (v.contact) g_oled.print("acquiring...");
            else g_oled.print("-- BPM");
            g_oled.setCursor(0, 55);
            g_oled.print("Press BTN2 to start");
            break;
        case core::MeasurementSession::State::Running: {
            const int pct = m.progressPct(nowMs);
            if (m.moving() || v.motion != ppg::MotionLevel::Still) {
                if (blink(nowMs, kBlinkFastMs)) g_oled.print("Keep still!");  // progress paused
            } else {
                g_oled.print("Measuring...");
            }
            if (v.bpm > 0) {
                g_oled.setCursor(84, 44);
                g_oled.printf("%ld", static_cast<long>(v.bpm));
            }
            drawProgressBar(0, 54, 100, 8, pct);
            g_oled.setCursor(104, 55);
            g_oled.printf("%d%%", pct);
            break;
        }
        case core::MeasurementSession::State::Done:
            drawMeasurementResult(m.result());
            break;
    }
}

// ── Layout 2: accelerometer & fall detection ────────────────────────────────
void renderFall(const AppState& s, uint32_t nowMs) {
    g_oled.setTextSize(1);
    g_oled.setCursor(0, 0);
    g_oled.print("MOTION / FALL");
    drawPageDots(s.layout, 3);
    hline(9);

    g_oled.setCursor(0, 11);
    if (!s.imu.ok) g_oled.print("IMU not found");
    else if (s.fall.alert()) {
        if (blink(nowMs, kBlinkFastMs)) g_oled.print("!!Risk: HIGH!!");
    } else {
        g_oled.print("Risk: LOW");
    }
    g_oled.setCursor(0, 21);
    g_oled.printf("Mag:%.2fg", s.imu.mag);
    g_oled.setCursor(70, 21);
    g_oled.printf("Dyn:%.2f", s.imu.motion.accelG);
    g_oled.setCursor(0, 30);
    g_oled.printf("Gyro:%3.0fdps", s.imu.motion.gyroDps);
    g_oled.setCursor(84, 30);
    g_oled.print(ppg::motionName(ppg::classifyMotion(s.imu.motion.accelG, s.imu.motion.gyroDps,
                                                     ppg::MotionThresholds())));
    hline(40);

    const uint32_t upSec = nowMs / 1000;
    g_oled.setCursor(0, 43);
    g_oled.printf("Up:%luh%02lum", static_cast<unsigned long>(upSec / 3600),
                  static_cast<unsigned long>((upSec % 3600) / 60));
    g_oled.setCursor(92, 43);
    g_oled.print("v" FW_VERSION);
    if (s.fall.alert()) {
        g_oled.setCursor(0, 54);
        if (blink(nowMs, kBlinkSlowMs)) g_oled.print("[BTN2]Reset alert");
    } else {
        drawBleStatus(s.bleConnected, 54);
    }
}

}  // namespace

bool begin() {
    i2c::Guard bus(kBusLockMs);
    g_ok = bus.ok() && g_oled.begin(SSD1306_SWITCHCAPVCC, cfg::kOledAddr);
    if (!g_ok) {
        Log.println("[OLED] FAILED");
        return false;
    }
    // Just switched on: a status read that says so can be trusted later.
    uint8_t status = 0;
    const bool read = readStatus(status);
    g_statusReadable = read && !(status & kStatusDisplayOff);
    if (read) Log.printf("[OLED] OK (status 0x%02X%s)\n", status, g_statusReadable ? "" : ", not usable");
    else Log.println("[OLED] OK (no status read)");
    return true;
}

void showMessage(const char* line1, const char* line2) {
    if (!g_ok) return;
    g_oled.clearDisplay();
    g_oled.setTextSize(1);
    g_oled.setTextColor(SSD1306_WHITE);
    if (line1) {
        g_oled.setCursor(0, 20);
        g_oled.print(line1);
    }
    if (line2) {
        g_oled.setCursor(0, 34);
        g_oled.print(line2);
    }
    flush();
}

void render(const AppState& s, uint32_t nowMs) {
    if (!g_ok) return;
    g_oled.clearDisplay();
    g_oled.setTextColor(SSD1306_WHITE);
    switch (s.layout) {
        case 1: renderHeartRate(s, nowMs); break;
        case 2: renderFall(s, nowMs); break;
        default: renderOverview(s, nowMs); break;
    }
    flush();  // only the transfer needs the bus; drawing is in RAM
}

void showPairingOpen(uint32_t remainingMs) {
    if (!g_ok) return;
    const unsigned long secs = (remainingMs + 999) / 1000;
    g_oled.clearDisplay();
    g_oled.setTextColor(SSD1306_WHITE);
    g_oled.setTextSize(1);
    g_oled.setCursor(0, 0);
    g_oled.print("BLE PAIRING OPEN");
    hline(10);
    g_oled.setCursor(0, 18);
    g_oled.print("Pair from phone/PC:");
    g_oled.setCursor(0, 30);
    g_oled.print(cfg::kBleName);
    g_oled.setCursor(0, 44);
    g_oled.printf("closes in %lu:%02lu", secs / 60, secs % 60);
    g_oled.setCursor(0, 54);
    g_oled.print("BTN1: cancel");
    flush();
}

void showPasskey(uint32_t passkey) {
    if (!g_ok) return;
    g_oled.clearDisplay();
    g_oled.setTextColor(SSD1306_WHITE);
    g_oled.setTextSize(1);
    g_oled.setCursor(0, 0);
    g_oled.print("BLE PAIRING CODE");
    hline(10);
    g_oled.setTextSize(3);
    g_oled.setCursor(10, 20);
    g_oled.printf("%06lu", static_cast<unsigned long>(passkey));
    g_oled.setTextSize(1);
    g_oled.setCursor(0, 54);
    g_oled.print("Type it on phone/PC");
    flush();
}

void maintain(uint32_t nowMs) {
    if (!g_ok || nowMs - g_lastRefreshMs < cfg::kOledRefreshMs) return;
    g_lastRefreshMs = nowMs;
    bool foundOff = false;
    uint8_t err = i2c::kOk;
    {
        i2c::Guard bus(kBusLockMs);
        if (!bus.ok()) return;
        uint8_t status = 0;
        foundOff = g_statusReadable && readStatus(status) && (status & kStatusDisplayOff);
        err = sendCommands(kConfig, sizeof(kConfig));
        // The controller's RAM may have gone with the glitch: the frame too.
        if (err == i2c::kOk && (g_lost || foundOff)) g_oled.display();
    }
    // Logging may wait for the USB host: not while holding the bus.
    if (err != i2c::kOk) {
        diag::i2cError(diag::Dev::Oled, err);
        if (!g_lost) diag::sensorLost(diag::Dev::Oled, i2c::errorName(err));
        g_lost = true;
        return;
    }
    if (g_lost) diag::sensorRecovered(diag::Dev::Oled);
    else if (foundOff) Log.println("[OLED] found switched off (supply or bus glitch?) -> configured again");
    g_lost = false;
}

void provokeGlitch() {
    static const uint8_t kGlitch[] = {SSD1306_DISPLAYOFF, SSD1306_CHARGEPUMP, kChargePumpOff, SSD1306_MEMORYMODE,
                                      kPageAddressing};
    if (!g_ok) {
        Log.println("[TEST] no OLED");
        return;
    }
    uint8_t err = i2c::kTimeout;
    {
        i2c::Guard bus(kBusLockMs);
        if (bus.ok()) err = sendCommands(kGlitch, sizeof(kGlitch));
    }
    if (err != i2c::kOk) {
        Log.printf("[TEST] OLED glitch not sent: %s\n", i2c::errorName(err));
        return;
    }
    Log.printf("[TEST] OLED switched off as a supply glitch would - it must come back within %lu s\n",
               static_cast<unsigned long>((cfg::kOledRefreshMs + 999) / 1000));
}

}  // namespace display
