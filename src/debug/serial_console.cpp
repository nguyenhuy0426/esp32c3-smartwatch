#include "debug/serial_console.h"

#include <Arduino.h>

#include <cstring>

#include "comm/ble_console.h"
#include "comm/ble_security.h"
#include "comm/wifi_ota.h"
#include "command_args.h"
#include "config.h"
#include "debug/diag.h"
#include "debug/log.h"
#include "drivers/i2c_bus.h"
#include "line_reader.h"
#include "settings/settings.h"
#include "ui/display.h"

namespace console {

namespace {

using core::argsOf;
using core::trim;

constexpr size_t kLineMax = 96;  // "wifi pass " + a 63-character WPA2 passphrase
constexpr size_t kBleChunk = 32;

using Reader = core::LineReader<kLineMax>;

volatile Mode g_mode = Mode::Stats;
Reader g_usbLine;  // one per source: interleaved input must not mix
Reader g_bleLine;

void printHeaders() {
    if (g_mode == Mode::Raw) Log.println("# R,idx,ms,ir,red,led_ir,led_red,motion_mg,gyro_dps,accel_ref_mg");
    if (g_mode != Mode::Quiet) {
        Log.println("# H,ms,contact,bpm,bpm_ac,sqi,bpm_beats,accepted,motion,spo2,ratio,corr,pi,"
                       "dc_ir,dc_red,led_ir,led_red,fs,ovf,channel,slope,est_us,site,motion_now,drift,spo2_fresh");
    }
}

void printHelp() {
    Log.println("Commands: help | stats | raw | quiet | scan | site [wrist|finger] | diag | i2ctest | ppgglitch");
    Log.println("  ota [on|off|pass <password>] | wifi [ssid <name>|pass <password>|forget] | ble [pair|forget]");
    Log.println("  hangtest <ppg|imu|ui|ota|ble|spin|irq|setup>  provoke a hang: the watch must restart");
    Log.println("  oledglitch  switch the OLED off as a glitch would | reboot");
    Log.printf("PPG %.0f Hz (ADC %d sps / avg %d), pulse %d us, range %d nA\n", cfg::kPpgOutputHz,
               cfg::kPpgAdcSampleRate, cfg::kPpgFifoAverage, cfg::kPpgPulseWidthUs, cfg::kPpgAdcRangeNa);
}

void setMode(Mode m, const char* name) {
    g_mode = m;
    Log.printf("[CON] mode=%s\n", name);
    printHeaders();
}

void siteCommand(const char* arg) {
    ppg::Site site;
    if (*arg && !ppg::parseSite(arg, site)) {
        Log.printf("[CON] unknown site '%s' (wrist|finger)\n", arg);
        return;
    }
    if (*arg) settings::setSite(site);
    Log.printf("[CON] site=%s\n", ppg::siteName(settings::site()));
}

void reportSaved(bool ok, const char* what, const char* rule) {
    if (ok) Log.printf("[CON] %s saved - used from the next \"ota on\"\n", what);
    else Log.printf("[CON] %s not saved: %s\n", what, rule);
}

void wifiCommand(char* args) {
    char* value = nullptr;
    if (*args == '\0') {
        ota::printStatus();
    } else if ((value = argsOf(args, "ssid"))) {
        reportSaved(ota::setNetwork(value), "WiFi network", "1-32 characters");
    } else if ((value = argsOf(args, "pass"))) {
        reportSaved(ota::setNetworkPassword(value), "WiFi password", "8-63 characters, or none");
    } else if (argsOf(args, "forget")) {
        Log.println(ota::forget() ? "[CON] WiFi and OTA settings erased" : "[CON] erase failed");
    } else {
        Log.println("[CON] usage: wifi [ssid <name> | pass <password> | forget]");
    }
}

void otaCommand(char* args) {
    char* value = nullptr;
    if (*args == '\0') {
        ota::printStatus();
    } else if (argsOf(args, "on")) {
        Log.printf("[CON] ota on: %s\n", ota::startName(ota::start()));
    } else if (argsOf(args, "off")) {
        Log.println(ota::stop() ? "[CON] ota off" : "[CON] WiFi stays on: new firmware on trial, or safe mode");
    } else if ((value = argsOf(args, "pass"))) {
        reportSaved(ota::setOtaPassword(value), "OTA password", "at least 8 characters");
    } else {
        Log.println("[CON] usage: ota [on | off | pass <password>]");
    }
}

// Names only the first word: a mistyped command may carry a password.
void unknownCommand(const char* cmd) {
    const int word = static_cast<int>(strcspn(cmd, " \t"));
    Log.printf("[CON] unknown '%.*s' (try help)\n", word, cmd);
}

// Safe mode runs no sensor tasks: the commands that need them are refused.
bool tasksRunning() {
    if (!diag::safeMode()) return true;
    Log.println("[CON] safe mode: the sensor tasks are not running");
    return false;
}

void i2cTestCommand() {
    if (tasksRunning()) i2c::selfTest([] { diag::alive(diag::Task::Ui); });
}

void ppgGlitchCommand() {
    if (tasksRunning()) diag::requestPpgGlitch();
}

void hangCommand(const char* arg) {
    if (!tasksRunning()) return;
    diag::Hang h;
    if (!diag::parseHang(arg, h)) {
        Log.println("[CON] usage: hangtest <ppg|imu|ui|ota|ble|spin|irq|setup>");
        return;
    }
    if (!diag::provokeHang(h)) Log.println("[CON] that task is not running (for ota: ota on first)");
}

void rebootCommand() {
    if (ota::uploading()) {
        Log.println("[CON] a firmware upload is in progress: it ends in a restart anyway");
        return;
    }
    diag::restart(diag::safeMode() ? "console reboot - leaving safe mode" : "console reboot");
}

void bleCommand(char* args) {
    if (*args == '\0') ble_security::printStatus();
    else if (argsOf(args, "pair")) ble_security::openPairing(millis());
    else if (argsOf(args, "forget")) ble_security::forgetAll();
    else Log.println("[CON] usage: ble [pair | forget]");
}

void execute(char* line) {
    char* cmd = trim(line);
    char* args = nullptr;
    if ((args = argsOf(cmd, "site"))) siteCommand(args);
    else if ((args = argsOf(cmd, "wifi"))) wifiCommand(args);
    else if ((args = argsOf(cmd, "ota"))) otaCommand(args);
    else if ((args = argsOf(cmd, "ble"))) bleCommand(args);
    else if ((args = argsOf(cmd, "hangtest"))) hangCommand(args);
    else if (!strcmp(cmd, "raw")) setMode(Mode::Raw, "raw");
    else if (!strcmp(cmd, "stats")) setMode(Mode::Stats, "stats");
    else if (!strcmp(cmd, "quiet")) setMode(Mode::Quiet, "quiet");
    else if (!strcmp(cmd, "scan")) i2c::scan();
    else if (!strcmp(cmd, "diag")) diag::printStatus();
    else if (!strcmp(cmd, "i2ctest")) i2cTestCommand();
    else if (!strcmp(cmd, "ppgglitch")) ppgGlitchCommand();
    else if (!strcmp(cmd, "oledglitch")) display::provokeGlitch();
    else if (!strcmp(cmd, "reboot")) rebootCommand();
    else if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) printHelp();
    else if (*cmd) unknownCommand(cmd);
}

void feed(Reader& reader, char c) {
    switch (reader.feed(c)) {
        case Reader::Result::Line: execute(reader.line()); break;
        case Reader::Result::TooLong: Log.println("[CON] line too long, ignored"); break;
        default: break;
    }
}

}  // namespace

void begin() {
    printHelp();
    printHeaders();
}

Mode mode() { return g_mode; }

void poll() {
    while (Serial.available() > 0) feed(g_usbLine, static_cast<char>(Serial.read()));
    char buf[kBleChunk];
    size_t n = 0;
    while ((n = ble_console::read(buf, sizeof(buf))) > 0) {
        for (size_t i = 0; i < n; ++i) feed(g_bleLine, buf[i]);
    }
}

void printRaw(uint32_t index, uint32_t ms, const ppg::PpgSample& s) {
    Log.printf("R,%lu,%lu,%lu,%lu,%u,%u,%d,%.1f,%d\n", static_cast<unsigned long>(index),
               static_cast<unsigned long>(ms), static_cast<unsigned long>(s.ir),
               static_cast<unsigned long>(s.red), s.ledIr, s.ledRed, static_cast<int>(s.motionG * 1000.0f),
               s.rotationDps, static_cast<int>(s.accelRef * 1000.0f));
}

void printStats(uint32_t ms, const ppg::PpgOutput& o, ppg::Site site, uint8_t ledIr, uint8_t ledRed,
                float fsActual, uint32_t overflows, uint32_t estimateUs) {
    Log.printf("H,%lu,%d,%.1f,%.1f,%.2f,%.1f,%d,%d,%.1f,%.3f,%.2f,%.3f,%.0f,%.0f,%u,%u,%.2f,%lu,%d,%.2f,%lu,%d,"
               "%d,%.1f,%d\n",
               static_cast<unsigned long>(ms), o.contact, o.bpm, o.bpmAutocorr, o.sqi, o.bpmBeats,
               o.accepted, static_cast<int>(o.motion), o.spo2, o.ratioR, o.corrRedIr, o.perfusionIndex, o.dcIr,
               o.dcRed, ledIr, ledRed, fsActual, static_cast<unsigned long>(overflows), static_cast<int>(o.channel),
               o.redIrSlope, static_cast<unsigned long>(estimateUs), static_cast<int>(site),
               static_cast<int>(o.motionNow), o.dcDriftPct, o.spo2Fresh);
}

}  // namespace console
