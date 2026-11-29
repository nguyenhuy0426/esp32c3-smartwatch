#include "comm/ble_service.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <freertos/semphr.h>

#include <algorithm>
#include <atomic>
#include <string>

#include "app_state.h"
#include "comm/ble_console.h"
#include "comm/ble_security.h"
#include "config.h"
#include "debug/diag.h"
#include "debug/log.h"
#include "settings/settings.h"

#ifdef USING_NIMBLE_ARDUINO_HEADERS
#include "nimble/porting/nimble/include/nimble/nimble_port.h"
#else
#include "nimble/nimble_port.h"
#endif

namespace ble {

namespace {

constexpr size_t kMsgMax = 64;  // longest vitals/motion message
constexpr uint32_t kNotifyLockMs = 5;
constexpr int kAdvMissesToRestart = 2;  // a check may fall between a connection and its callback
// Readable and writable only over a link secured by passkey pairing.
constexpr uint32_t kSecureRead = NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::READ_ENC | NIMBLE_PROPERTY::READ_AUTHEN;
constexpr uint32_t kSecureWrite = NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::WRITE_ENC |
                                  NIMBLE_PROPERTY::WRITE_AUTHEN;
constexpr UBaseType_t kProbeQueueRoom = 2;  // leave the host's own events a free slot

NimBLECharacteristic* g_mpuChar = nullptr;
NimBLECharacteristic* g_healthChar = nullptr;
SemaphoreHandle_t g_notifyMutex = nullptr;
std::atomic<bool> g_connected{false};
ble_npl_event g_probe;
std::atomic<bool> g_probePending{false};
uint32_t g_lastCheckMs = 0;
int g_advMisses = 0;

// "Connected" (BLE icon, notifications): a secured link exists.
void setConnected(bool on) {
    if (g_connected.exchange(on) == on) return;
    app::update([on](AppState& s) { s.bleConnected = on; });
}

// Advertising stops on a connection; it resumes while there is room for one
// more client, so a laptop console can join the phone app.
class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* server, NimBLEConnInfo& info) override {
        const uint8_t clients = server->getConnectedCount();
        Log.printf("[BLE] Connected %s (%u client(s))\n", info.getAddress().toString().c_str(), clients);
        if (clients < cfg::kBleMaxClients) ble_security::advertise();
        ble_security::onConnect(info.getConnHandle());
    }
    void onDisconnect(NimBLEServer* server, NimBLEConnInfo& info, int reason) override {
        ble_console::onDisconnect(info.getConnHandle());
        ble_security::onDisconnect(info.getConnHandle());
        const uint8_t clients = server->getConnectedCount();  // without this one
        if (clients == 0) setConnected(false);  // else ble::poll() recounts the secured ones
        Log.printf("[BLE] Disconnected reason=%d (%u client(s) left) -> advertising\n", reason, clients);
        ble_security::advertise();
    }
    // Passkey and repeated pairing: ble_security's own handler for each link.
    uint32_t onPassKeyDisplay() override { return ble_security::strayPasskey(); }
    void onAuthenticationComplete(NimBLEConnInfo& info) override { ble_security::onAuthComplete(info); }
};

class CommandCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
        const std::string val = c->getValue();
        const uint32_t now = millis();
        if (val == "FALL:YES") {
            app::update([now](AppState& s) { s.fall.raise(now); });
        } else if (val == "FALL:NO") {
            app::update([](AppState& s) { s.fall.clear(); });
        } else if (val.rfind("SITE:", 0) == 0) {  // SITE:WRIST | SITE:FINGER
            ppg::Site site;
            if (ppg::parseSite(val.c_str() + 5, site)) settings::setSite(site);
            else Log.printf("[BLE] Unknown site '%s'\n", val.c_str() + 5);
        } else if (val == "RESET") {
            Log.println("[BLE] RESET command");
        } else {
            Log.printf("[BLE] Unknown command '%s'\n", val.c_str());
        }
    }
};

class DatetimeCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
        const std::string val = c->getValue();
        core::DateTime dt;
        if (!core::parseDateTime(val.c_str(), dt)) {
            Log.printf("[RTC] Rejected '%s'\n", val.c_str());
            return;
        }
        const uint32_t now = millis();
        app::update([&dt, now](AppState& s) { s.clock.sync(dt, now); });
        Log.printf("[RTC] Synced %04u-%02u-%02u %02u:%02u:%02u\n", dt.year, dt.month, dt.day,
                      dt.hour, dt.minute, dt.second);
    }
};

// Runs on the NimBLE host task: it still handles its events.
void onProbe(ble_npl_event*) {
    g_probePending = false;
    diag::alive(diag::Task::Ble);
}

// Posting waits for room in the host's queue, without a time limit; a stalled
// host must not stall the caller too. So: one probe in flight at most, and
// none into a (nearly) full queue - the missing heartbeat tells the same story.
void probeHost() {
    if (g_probePending.exchange(true)) return;
    ble_npl_eventq* q = nimble_port_get_dflt_eventq();
    if (uxQueueSpacesAvailable(q->q) < kProbeQueueRoom) {
        g_probePending = false;
        return;
    }
    ble_npl_eventq_put(q, &g_probe);
}

void checkAdvertising() {
    const bool roomForClient = NimBLEDevice::getServer()->getConnectedCount() < cfg::kBleMaxClients;
    if (!ble_hs_synced() || !roomForClient || NimBLEDevice::getAdvertising()->isAdvertising()) {
        g_advMisses = 0;
        return;
    }
    if (++g_advMisses < kAdvMissesToRestart) return;
    g_advMisses = 0;
    const bool ok = ble_security::advertise();
    Log.printf("[BLE] advertising had stopped -> %s\n", ok ? "restarted" : "restart failed, trying again");
}

// Through setValue() + notify(): only to peers that subscribed, which takes a
// secured link (CCCD permissions, ble_security.h). The notify(data, len)
// overload without a peer skips that check.
void notify(NimBLECharacteristic* ch, const char* buf, size_t len) {
    if (!g_connected || !ch) return;
    if (xSemaphoreTake(g_notifyMutex, pdMS_TO_TICKS(kNotifyLockMs)) != pdTRUE) return;
    ch->setValue(reinterpret_cast<const uint8_t*>(buf), len);
    ch->notify();
    xSemaphoreGive(g_notifyMutex);
}

}  // namespace

void begin() {
    g_notifyMutex = xSemaphoreCreateMutex();
    configASSERT(g_notifyMutex);

    NimBLEDevice::init(cfg::kBleName);
    NimBLEDevice::setMTU(cfg::kBleMtu);
    ble_npl_event_init(&g_probe, onProbe, nullptr);
    ble_security::begin();
    NimBLEServer* server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());

    NimBLEService* svc = server->createService(cfg::kServiceUuid);
    g_mpuChar = svc->createCharacteristic(cfg::kCharMpuUuid, kSecureRead | NIMBLE_PROPERTY::NOTIFY);
    g_healthChar = svc->createCharacteristic(cfg::kCharHealthUuid, kSecureRead | NIMBLE_PROPERTY::NOTIFY);
    NimBLECharacteristic* cmd = svc->createCharacteristic(cfg::kCharCommandUuid, kSecureWrite);
    cmd->setCallbacks(new CommandCallbacks());
    NimBLECharacteristic* dt = svc->createCharacteristic(cfg::kCharDatetimeUuid, kSecureWrite);
    dt->setCallbacks(new DatetimeCallbacks());
    ble_console::begin(server);
    server->start();  // also starts its services

    ble_security::advertise();  // name and service UUID: see there
    Log.println("[BLE] Advertising");
    // The host's heartbeat, stamped by the probes from poll(). Not in safe
    // mode: there WiFi is the way out, and a restart would cut it off.
    if (!diag::safeMode()) diag::watch(diag::Task::Ble);
}

void poll(uint32_t nowMs) {
    if (nowMs - g_lastCheckMs < cfg::kBleCheckMs) return;
    g_lastCheckMs = nowMs;
    probeHost();
    checkAdvertising();
    setConnected(ble_security::poll(nowMs) > 0);
}

bool connected() { return g_connected; }

void sendMotion(const float* mags, int count) {
    char buf[kMsgMax];
    int pos = snprintf(buf, sizeof(buf), "M:");
    for (int i = 0; i < count && pos < static_cast<int>(sizeof(buf)) - 7; ++i) {
        if (i > 0) buf[pos++] = '|';
        pos += snprintf(buf + pos, sizeof(buf) - pos, "%.2f", mags[i]);
    }
    notify(g_mpuChar, buf, static_cast<size_t>(pos));
}

void sendHealth(const Vitals& v, bool fall) {
    char buf[kMsgMax];
    const int len = snprintf(buf, sizeof(buf), "B:%ld,S:%ld,F:%d,FALL:%d,PI:%.2f,MOV:%d", static_cast<long>(v.bpm),
                             static_cast<long>(v.spo2), v.contact ? 1 : 0, fall ? 1 : 0, v.perfusionIndex,
                             static_cast<int>(v.motion));
    notify(g_healthChar, buf, static_cast<size_t>(std::min(len, static_cast<int>(sizeof(buf)) - 1)));
}

}  // namespace ble
