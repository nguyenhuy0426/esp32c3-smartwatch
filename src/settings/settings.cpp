#include "settings/settings.h"

#include <Arduino.h>
#include <Preferences.h>

#include <atomic>

#include "debug/log.h"

namespace settings {

namespace {

constexpr char kNamespace[] = "watch";
constexpr char kKeySite[] = "site";
constexpr uint32_t kPersistDelayMs = 2000;  // quiet time before writing flash

std::atomic<uint8_t> g_site{static_cast<uint8_t>(ppg::Site::Wrist)};
std::atomic<uint32_t> g_changedMs{0};
std::atomic<bool> g_dirty{false};
uint8_t g_stored = static_cast<uint8_t>(ppg::Site::Wrist);  // persistPending() only

bool persist(uint8_t site) {
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;
    const bool ok = prefs.putUChar(kKeySite, site) == sizeof(uint8_t);
    prefs.end();
    return ok;
}

}  // namespace

void begin() {
    Preferences prefs;
    uint8_t stored = static_cast<uint8_t>(ppg::Site::Wrist);
    if (prefs.begin(kNamespace, true)) {  // read-only open fails until first write
        stored = prefs.getUChar(kKeySite, stored);
        prefs.end();
    }
    if (stored > static_cast<uint8_t>(ppg::Site::Finger)) stored = static_cast<uint8_t>(ppg::Site::Wrist);
    g_site = stored;
    g_stored = stored;
    Log.printf("[CFG] site=%s\n", ppg::siteName(site()));
}

ppg::Site site() { return static_cast<ppg::Site>(g_site.load()); }

void setSite(ppg::Site s) {
    const uint8_t v = static_cast<uint8_t>(s);
    if (g_site.exchange(v) == v) return;
    g_changedMs = millis();
    g_dirty = true;
    Log.printf("[CFG] site=%s\n", ppg::siteName(s));
}

void toggleSite() {
    uint8_t cur = g_site.load();
    uint8_t next;
    do {
        next = cur == static_cast<uint8_t>(ppg::Site::Wrist) ? static_cast<uint8_t>(ppg::Site::Finger)
                                                             : static_cast<uint8_t>(ppg::Site::Wrist);
    } while (!g_site.compare_exchange_weak(cur, next));
    g_changedMs = millis();
    g_dirty = true;
    Log.printf("[CFG] site=%s\n", ppg::siteName(static_cast<ppg::Site>(next)));
}

void persistPending(uint32_t nowMs) {
    if (!g_dirty || nowMs - g_changedMs.load() < kPersistDelayMs) return;
    g_dirty = false;
    const uint8_t v = g_site.load();  // a change after this re-arms g_dirty
    if (v == g_stored) return;
    if (persist(v)) {
        g_stored = v;
    } else {
        g_dirty = true;  // retry on a later call
        g_changedMs = nowMs;
        Log.println("[CFG] NVS write failed, will retry");
    }
}

}  // namespace settings
