#include "comm/wifi_ota.h"

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <MD5Builder.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_ota_ops.h>
#include <esp_timer.h>

#include <algorithm>
#include <atomic>
#include <cstring>

#include "config.h"
#include "debug/diag.h"
#include "debug/log.h"
#include "firmware_trial.h"

// Arduino core hook (esp32-hal-misc.c): by default initArduino() confirms a
// new firmware at once. Returning true leaves that to judgeTrial().
extern "C" bool verifyRollbackLater() { return true; }

namespace ota {

namespace {

constexpr char kNamespace[] = "wifi_ota";
constexpr char kKeySsid[] = "ssid";
constexpr char kKeyPass[] = "pass";
constexpr char kKeyOtaMd5[] = "ota_md5";
constexpr size_t kSsidMax = 32;
constexpr size_t kPassMin = 8;   // WPA2 passphrase
constexpr size_t kPassMax = 63;
constexpr size_t kOtaPassMin = 8;
constexpr size_t kMd5Hex = 32;
constexpr uint32_t kPollMs = 20;
constexpr uint32_t kAliveMaxAgeMs = 2000;
constexpr uint32_t kRollbackLogMs = 100;  // let the reason reach the console
constexpr uint32_t kBackstopMarginMs = 5000;  // judgeTrial() normally decides first
constexpr int kProgressStepPct = 10;

enum class State : uint8_t { Off, Connecting, Ready, Uploading, Stopping };

struct Credentials {
    char ssid[kSsidMax + 1];
    char pass[kPassMax + 1];
    char otaMd5[kMd5Hex + 1];
};

Credentials g_creds{};  // written by start() only while the task is not running
std::atomic<State> g_state{State::Off};
std::atomic<bool> g_stopRequest{false};
std::atomic<uint32_t> g_offAtMs{0};
std::atomic<bool> g_onTrial{false};
std::atomic<bool> g_keepOn{false};  // safe mode
esp_timer_handle_t g_backstop = nullptr;
core::FirmwareTrial g_trial({cfg::kOtaTrialConfirmMs, cfg::kOtaTrialDeadlineMs});
int g_lastStep = -1;  // upload progress, in kProgressStepPct steps
bool g_listening = false;  // ArduinoOTA began (OTA task only)

const char* stateName(State s) {
    switch (s) {
        case State::Off: return "off";
        case State::Connecting: return "joining WiFi";
        case State::Ready: return "ready";
        case State::Uploading: return "receiving firmware";
        default: return "stopping";
    }
}

const char* wifiStatusName(wl_status_t s) {
    switch (s) {
        case WL_NO_SSID_AVAIL: return "network not found - 2.4 GHz and in range?";
        case WL_CONNECT_FAILED: return "connection refused - wrong password?";
        case WL_CONNECTION_LOST: return "connection lost";
        case WL_DISCONNECTED: return "no answer";
        default: return "not connected";
    }
}

const char* otaErrorName(ota_error_t e) {
    switch (e) {
        case OTA_AUTH_ERROR: return "wrong OTA password";
        case OTA_BEGIN_ERROR: return "image does not fit the OTA partition";
        case OTA_CONNECT_ERROR: return "cannot reach the laptop - firewall on its upload port?";
        case OTA_RECEIVE_ERROR: return "transfer stalled";
        case OTA_END_ERROR: return "image incomplete or MD5 mismatch";
        default: return "unknown";
    }
}

bool timeReached(uint32_t now, uint32_t at) { return static_cast<int32_t>(now - at) >= 0; }

Start loadCredentials(Credentials& c) {
    c = Credentials{};
    Preferences prefs;
    if (!prefs.begin(kNamespace, true)) return Start::NoNetwork;  // nothing stored yet
    if (prefs.isKey(kKeySsid)) prefs.getString(kKeySsid, c.ssid, sizeof(c.ssid));
    if (prefs.isKey(kKeyPass)) prefs.getString(kKeyPass, c.pass, sizeof(c.pass));
    if (prefs.isKey(kKeyOtaMd5)) prefs.getString(kKeyOtaMd5, c.otaMd5, sizeof(c.otaMd5));
    prefs.end();
    if (c.ssid[0] == '\0') return Start::NoNetwork;
    if (strlen(c.otaMd5) != kMd5Hex) return Start::NoOtaPassword;
    return Start::Started;
}

bool store(const char* key, const char* value) {
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;
    const bool ok = prefs.putString(key, value) == strlen(value);
    prefs.end();
    return ok;
}

// ── upload callbacks (run inside ArduinoOTA.handle(), on the OTA task) ──────

void onUploadStart() {
    diag::alive(diag::Task::Ota);
    g_state = State::Uploading;
    g_lastStep = -1;
    Log.println("[OTA] receiving firmware...");
}

void onUploadProgress(unsigned done, unsigned total) {
    diag::alive(diag::Task::Ota);  // an upload blocks the task loop for its whole length
    const int step = total ? static_cast<int>(100ULL * done / total) / kProgressStepPct : 0;
    if (step <= g_lastStep) return;
    g_lastStep = step;
    Log.printf("[OTA] %d%%\n", step * kProgressStepPct);
}

void onUploadEnd() {
    Log.printf("[OTA] firmware written, MD5 ok -> rebooting into it (task stack high-water %u B)\n",
               uxTaskGetStackHighWaterMark(nullptr));
}

void onUploadError(ota_error_t e) {
    Log.printf("[OTA] upload failed: %s\n", otaErrorName(e));
    // A bad password needs no upload slot: it must not keep WiFi on.
    if (e != OTA_AUTH_ERROR) g_offAtMs = millis() + cfg::kOtaIdleOffMs;
    g_state = State::Ready;
}

// ── maintenance task ────────────────────────────────────────────────────────

void joinWifi() {
    WiFi.persistent(false);  // the credentials live in our NVS namespace only
    WiFi.setHostname(cfg::kOtaHostname);
    WiFi.mode(WIFI_STA);
    WiFi.begin(g_creds.ssid, g_creds.pass[0] ? g_creds.pass : nullptr);
    Log.println("[OTA] WiFi on, joining the stored network...");
}

void startListener(uint32_t now) {
    ArduinoOTA.setHostname(cfg::kOtaHostname)
        .setPort(cfg::kOtaPort)
        .setPasswordHash(g_creds.otaMd5)
        .setMdnsEnabled(true)
        .onStart(onUploadStart)
        .onProgress(onUploadProgress)
        .onEnd(onUploadEnd)
        .onError(onUploadError);
    ArduinoOTA.begin();
    g_listening = true;
    g_offAtMs = now + cfg::kOtaIdleOffMs;
    g_state = State::Ready;
    Log.printf("[OTA] ready: %s.local (%s), RSSI %d dBm\n", cfg::kOtaHostname, WiFi.localIP().toString().c_str(),
               WiFi.RSSI());
    Log.printf("[OTA] upload: pio run -t upload --upload-port %s.local - ", cfg::kOtaHostname);
    if (g_keepOn) Log.println("WiFi stays on (safe mode)");
    else Log.printf("WiFi off after %lu min idle\n", static_cast<unsigned long>(cfg::kOtaIdleOffMs / 60000));
}

void judgeTrial(uint32_t now) {
    const bool tasksOk = diag::tasksAlive(kAliveMaxAgeMs);
    const bool otaOk = g_state != State::Connecting && WiFi.isConnected();
    switch (g_trial.update(now, tasksOk && otaOk)) {
        case core::FirmwareTrial::Verdict::Confirm: {
            const esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
            g_onTrial = false;
            if (g_backstop) esp_timer_stop(g_backstop);
            if (err == ESP_OK) Log.println("[OTA] new firmware v" FW_VERSION " confirmed: it stays");
            else Log.printf("[OTA] confirming failed (%s): the next reset rolls back\n", esp_err_to_name(err));
            break;
        }
        case core::FirmwareTrial::Verdict::Rollback:
            Log.printf("[OTA] new firmware failed its trial (%s) -> back to the previous firmware\n",
                       tasksOk ? "WiFi/OTA did not come back" : "a task stopped");
            delay(kRollbackLogMs);
            esp_ota_mark_app_invalid_rollback_and_reboot();
            Log.println("[OTA] no previous firmware to return to: keeping this one");  // only if no reboot
            g_onTrial = false;
            break;
        default:
            break;
    }
}

bool shouldStop(uint32_t now, uint32_t joinStartMs) {
    // On until the new firmware is judged / until the next reboot; a failed
    // join is retried by the WiFi driver (auto-reconnect).
    if (g_onTrial || g_keepOn) return false;
    if (g_stopRequest) return true;
    const State s = g_state;
    if (s == State::Connecting && now - joinStartMs >= cfg::kWifiConnectTimeoutMs) {
        Log.printf("[OTA] WiFi not joined: %s\n", wifiStatusName(WiFi.status()));
        return true;
    }
    if (s == State::Ready && timeReached(now, g_offAtMs)) {
        Log.println("[OTA] no upload for a while");
        return true;
    }
    return false;
}

void reportLink(bool& wasUp) {
    const bool up = WiFi.isConnected();
    if (up == wasUp) return;
    wasUp = up;
    if (up) Log.printf("[OTA] WiFi back (%s)\n", WiFi.localIP().toString().c_str());
    else Log.printf("[OTA] WiFi lost: %s - reconnecting\n", wifiStatusName(WiFi.status()));
}

void shutdown() {
    if (g_listening) ArduinoOTA.end();  // also stops mDNS
    g_listening = false;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    Log.printf("[OTA] WiFi off (task stack high-water %u B)\n", uxTaskGetStackHighWaterMark(nullptr));
    diag::unwatch(diag::Task::Ota);  // before Off: a new task may watch() right after
    g_stopRequest = false;
    g_state = State::Off;  // last: start() may launch a new task from here on
}

void otaTask(void*) {
    diag::watch(diag::Task::Ota);
    joinWifi();
    const uint32_t joinStartMs = millis();
    bool linkUp = false;
    for (;;) {
        diag::alive(diag::Task::Ota);
        const uint32_t now = millis();
        if (shouldStop(now, joinStartMs)) break;
        if (g_state == State::Connecting && WiFi.isConnected()) {
            linkUp = true;
            startListener(now);
        } else if (g_state == State::Ready) {
            reportLink(linkUp);
            ArduinoOTA.handle();  // runs a whole upload once one starts
        }
        if (g_onTrial) judgeTrial(millis());
        vTaskDelay(pdMS_TO_TICKS(kPollMs));
    }
    g_state = State::Stopping;  // start() now answers "stopping" instead of "already on"
    shutdown();
    vTaskDelete(nullptr);
}

// Last line of defence: rolls back even if the OTA task (or setup()) hangs and
// never reaches a verdict. Runs on the esp_timer task.
void onBackstop(void*) {
    if (!g_onTrial) return;
    Log.println("[OTA] new firmware never confirmed -> back to the previous firmware");
    delay(kRollbackLogMs);
    esp_ota_mark_app_invalid_rollback_and_reboot();
}

void armBackstop() {
    const esp_timer_create_args_t args = {onBackstop, nullptr, ESP_TIMER_TASK, "ota_trial", false};
    if (esp_timer_create(&args, &g_backstop) != ESP_OK) {
        Log.println("[OTA] trial backstop timer failed: only a reset rolls a hung firmware back");
        return;
    }
    const int64_t dueUs = static_cast<int64_t>(cfg::kOtaTrialDeadlineMs + kBackstopMarginMs) * 1000;
    esp_timer_start_once(g_backstop, static_cast<uint64_t>(std::max<int64_t>(dueUs - esp_timer_get_time(), 0)));
}

}  // namespace

void armTrial() {
    const esp_partition_t* running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(running, &state) != ESP_OK || state != ESP_OTA_IMG_PENDING_VERIFY) return;
    g_onTrial = true;
    armBackstop();
    Log.printf("[OTA] first boot of v" FW_VERSION " (%s): on trial - kept after %lu s healthy on WiFi, else "
               "rolled back within %lu s. Keep the USB port closed until then (opening it resets the chip).\n",
               running->label, static_cast<unsigned long>(cfg::kOtaTrialConfirmMs / 1000),
               static_cast<unsigned long>(cfg::kOtaTrialDeadlineMs / 1000));
}

void begin() {
    if (!g_onTrial) return;
    const Start r = start();
    if (r != Start::Started) {
        Log.printf("[OTA] cannot start WiFi (%s): rolling back within %lu s\n", startName(r),
                   static_cast<unsigned long>(cfg::kOtaTrialDeadlineMs / 1000));
    }
}

void beginSafeMode() {
    g_keepOn = true;
    const Start r = start();
    if (r != Start::Started) {
        Log.printf("[OTA] safe mode without WiFi (%s): only a USB upload can replace the firmware\n", startName(r));
    }
}

Start start() {
    State expected = State::Off;
    if (!g_state.compare_exchange_strong(expected, State::Connecting)) {
        // "ota off" queued or shutting down: WiFi goes off anyway, say so.
        if (g_stopRequest || expected == State::Stopping) return Start::Stopping;
        g_offAtMs = millis() + cfg::kOtaIdleOffMs;
        return Start::AlreadyOn;
    }
    // The task is not running: g_creds is ours until it starts.
    const Start loaded = loadCredentials(g_creds);
    if (loaded != Start::Started) {
        g_state = State::Off;
        return loaded;
    }
    g_stopRequest = false;
    if (xTaskCreate(otaTask, "ota", cfg::kOtaTaskStack, nullptr, cfg::kOtaTaskPrio, nullptr) != pdPASS) {
        g_state = State::Off;
        return Start::Failed;
    }
    return Start::Started;
}

bool stop() {
    if (g_onTrial || g_keepOn) return false;
    if (g_state != State::Off) g_stopRequest = true;
    return true;
}

bool uploading() { return g_state == State::Uploading; }

const char* startName(Start s) {
    switch (s) {
        case Start::Started: return "started";
        case Start::AlreadyOn: return "already on, idle timer restarted";
        case Start::Stopping: return "WiFi is switching off - run it again in a moment";
        case Start::NoNetwork: return "no WiFi network set (console: wifi ssid <name>)";
        case Start::NoOtaPassword: return "no OTA password set (console: ota pass <password>)";
        default: return "could not start the OTA task";
    }
}

void printStatus() {
    const State s = g_state;
    Log.printf("[OTA] WiFi maintenance: %s", stateName(s));
    if (s == State::Ready || s == State::Uploading) {
        Log.printf(" at %s.local (%s), RSSI %d dBm", cfg::kOtaHostname, WiFi.localIP().toString().c_str(),
                   WiFi.RSSI());
        if (!g_keepOn) Log.printf(", off in %ld s", static_cast<long>(static_cast<int32_t>(g_offAtMs - millis()) / 1000));
    }
    if (g_keepOn) Log.print(" - safe mode keeps it on");
    Credentials c;
    loadCredentials(c);
    Log.println();
    if (c.ssid[0]) Log.printf("[OTA] network '%s'\n", c.ssid);  // the BLE console link is encrypted
    Log.printf("[OTA] network %s, WiFi password %s, OTA password %s\n", c.ssid[0] ? "set" : "NOT SET",
               c.pass[0] ? "set" : "none (open network)", strlen(c.otaMd5) == kMd5Hex ? "set" : "NOT SET");
    Log.printf("[OTA] firmware v" FW_VERSION " in %s: %s\n", esp_ota_get_running_partition()->label,
               g_onTrial ? "ON TRIAL" : "confirmed");
}

bool setNetwork(const char* ssid) {
    const size_t len = strlen(ssid);
    return len > 0 && len <= kSsidMax && store(kKeySsid, ssid);
}

bool setNetworkPassword(const char* password) {
    const size_t len = strlen(password);
    if (len == 0) {
        Preferences prefs;
        if (!prefs.begin(kNamespace, false)) return false;
        prefs.remove(kKeyPass);  // false when it was not set: open either way
        prefs.end();
        return true;
    }
    return len >= kPassMin && len <= kPassMax && store(kKeyPass, password);
}

// Stored as MD5(password), the form ArduinoOTA checks uploads against.
bool setOtaPassword(const char* password) {
    if (strlen(password) < kOtaPassMin) return false;
    MD5Builder md5;
    md5.begin();
    md5.add(password);
    md5.calculate();
    return store(kKeyOtaMd5, md5.toString().c_str());
}

bool forget() {
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;
    const bool ok = prefs.clear();
    prefs.end();
    return ok;
}

}  // namespace ota
