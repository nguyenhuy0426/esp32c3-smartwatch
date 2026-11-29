#include "comm/ble_security.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <esp_random.h>

#include <string>

#include "config.h"
#include "debug/log.h"
#include "pairing_gate.h"
#include "passkey.h"
#include "unsecured_links.h"

// NimBLE host (ble_gatts.c): access rights of every client configuration
// descriptor (CCCD). Not in a public header; must be set before the GATT
// server starts.
extern "C" void ble_gatts_set_clt_cfg_perm_flags(uint8_t flags);

namespace ble_security {

namespace {

using GapHandler = int (*)(ble_gap_event*, void*);

// NimBLE-Arduino's server handles the GAP events of its links in a private
// function; our per-link handler (onGapEvent) passes on every event it does
// not handle itself. An explicit template instantiation may name a private
// member (C++17 [temp.explicit]/12), which hands us its address - checked
// against GapHandler at compile time.
GapHandler serverGapHandler();
template <GapHandler Handler>
struct ServerGapHandlerOf {
    friend GapHandler serverGapHandler() { return Handler; }
};
template struct ServerGapHandlerOf<&NimBLEServer::handleGapEvent>;

constexpr int kMaxBonds = CONFIG_BT_NIMBLE_MAX_BONDS;
constexpr uint32_t kLogBeforeDropMs = 50;

// Shared by the NimBLE host task and the ui task (or safe-mode loop).
portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;
core::PairingGate g_gate({cfg::kBlePairWindowMs, cfg::kBlePasskeyShowMs});
core::UnsecuredLinks g_unsecured;
uint32_t g_passkey = 0;

class Lock {
 public:
    Lock() { portENTER_CRITICAL(&g_lock); }
    ~Lock() { portEXIT_CRITICAL(&g_lock); }
    Lock(const Lock&) = delete;
    Lock& operator=(const Lock&) = delete;
};

uint32_t randomWord() { return esp_random(); }  // true random while the radio is on

void drop(uint16_t link) { NimBLEDevice::getServer()->disconnect(link); }

std::string idAddress(uint16_t link) {
    ble_gap_conn_desc desc;
    if (ble_gap_conn_find(link, &desc) != 0) return "?";
    return NimBLEAddress(desc.peer_id_addr).toString();
}

// The phone or PC asks for a passkey: shown only to the link the owner
// opened pairing for. Anyone else is dropped before a passkey exists.
void showPasskeyTo(uint16_t link) {
    const uint32_t now = millis();
    const uint32_t passkey = core::drawPasskey(randomWord);  // fresh each time: a reused one leaks bit by bit
    bool open = false, admitted = false;
    {
        Lock lock;
        open = g_gate.isOpen(now);
        admitted = g_gate.admit(link, now);
        if (admitted) g_passkey = passkey;
    }
    if (!admitted) {
        Log.printf("[BLE] %s: pairing refused - %s\n", idAddress(link).c_str(),
                   open ? "another device is pairing" : "not open (hold BTN1 3 s on the watch)");
        drop(link);
        return;
    }
    ble_sm_io io{};
    io.action = BLE_SM_IOACT_DISP;
    io.passkey = passkey;
    const int rc = ble_sm_inject_io(link, &io);
    if (rc != 0) {
        {
            Lock lock;
            g_gate.ended(link, false);
        }
        Log.printf("[BLE] pairing: passkey not taken by the host (rc=%d)\n", rc);
        drop(link);
        return;
    }
    Log.printf("[BLE] %s: pairing - passkey shown on the watch screen\n", idAddress(link).c_str());
}

// A paired address wants a new pairing: its stored key would be erased
// before any passkey is checked - so only while the owner has pairing open.
int pairAgain(uint16_t link) {
    ble_gap_conn_desc desc;
    if (ble_gap_conn_find(link, &desc) != 0) return BLE_GAP_REPEAT_PAIRING_IGNORE;
    bool open = false;
    {
        Lock lock;
        open = g_gate.isOpen(millis());
    }
    const std::string addr = NimBLEAddress(desc.peer_id_addr).toString();
    if (!open) {
        Log.printf("[BLE] %s: paired device asked to pair again - refused, pairing not open\n", addr.c_str());
        drop(link);  // ignoring alone leaves the peer waiting 30 s
        return BLE_GAP_REPEAT_PAIRING_IGNORE;
    }
    // The host asks again while the key is still there: a failed erase
    // answered with "retry" would spin it forever.
    if (ble_store_util_delete_peer(&desc.peer_id_addr) != 0) {
        Log.printf("[BLE] %s: pairing again - old key could not be erased, refused\n", addr.c_str());
        drop(link);
        return BLE_GAP_REPEAT_PAIRING_IGNORE;
    }
    Log.printf("[BLE] %s: pairing again - its old key erased\n", addr.c_str());
    return BLE_GAP_REPEAT_PAIRING_RETRY;
}

bool failedConnect(const ble_gap_event* event) {
    return event->type == BLE_GAP_EVENT_CONNECT && event->connect.status != 0 &&
           event->connect.status != BLE_ERR_UNSUPP_REM_FEATURE;  // the library's "not a real error"
}

// Every link made from our advertising has this as its GAP event handler,
// from its first event on - security events can arrive before NimBLE reports
// the connection.
int onGapEvent(ble_gap_event* event, void* arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_PASSKEY_ACTION:
            if (event->passkey.params.action == BLE_SM_IOACT_DISP) {
                showPasskeyTo(event->passkey.conn_handle);
            } else {
                // Numeric comparison or typing a code into the watch: not with
                // its display-only I/O - and the library would just accept.
                Log.printf("[BLE] pairing method %d not supported - link dropped\n",
                           event->passkey.params.action);
                drop(event->passkey.conn_handle);
            }
            return 0;
        case BLE_GAP_EVENT_REPEAT_PAIRING:
            return pairAgain(event->repeat_pairing.conn_handle);
        default:
            break;
    }
    if (failedConnect(event)) {
        // The library would restart advertising with its own handler.
        // (a failed read of the peer's features: the link exists, but the
        // library would never track it)
        Log.printf("[BLE] connection failed (rc=%d) -> advertising\n", event->connect.status);
        drop(event->connect.conn_handle);
        advertise();
        return 0;
    }
    return serverGapHandler()(event, arg);
}

int bondedPeers(ble_addr_t (&peers)[kMaxBonds]) {
    int count = 0;
    return ble_store_util_bonded_peers(peers, &count, kMaxBonds) == 0 ? count : -1;
}

bool isKey(int objType) { return objType == BLE_STORE_OBJ_TYPE_OUR_SEC || objType == BLE_STORE_OBJ_TYPE_PEER_SEC; }

// Only a passkey-protected key (pairing opened by the owner) may push the
// oldest pairing out of a full store. Anything else - the key or address
// record of a pairing without the passkey, which is erased right after
// (onAuthComplete), or a subscription - is not stored. Not the library's
// ble_store_util_status_rr(): its unpair refuses phones while advertising.
class StoreGuard : public NimBLEDeviceCallbacks {
    int onStoreStatus(ble_store_status_event* event, void*) override {
        if (event->event_code != BLE_STORE_EVENT_OVERFLOW) return 0;
        if (!isKey(event->overflow.obj_type) || !event->overflow.value->sec.authenticated) return BLE_HS_ESTORE_CAP;
        ble_addr_t peers[kMaxBonds];
        if (bondedPeers(peers) <= 0 || ble_store_util_delete_peer(&peers[0]) != 0) return BLE_HS_ESTORE_CAP;
        Log.printf("[BLE] pairing store full - oldest pairing %s erased\n", NimBLEAddress(peers[0]).toString().c_str());
        return 0;  // the store tries the write again
    }
};

StoreGuard g_storeGuard;

// Pairings from before passkey pairing (or without Secure Connections) give
// no access, but take one of the few slots: erased at boot.
void eraseUnprotectedBonds() {
    ble_addr_t peers[kMaxBonds];
    const int count = bondedPeers(peers);
    int erased = 0;
    for (int i = 0; i < count; ++i) {
        ble_store_key_sec key{};
        key.peer_addr = peers[i];
        ble_store_value_sec value{};
        if (ble_store_read_peer_sec(&key, &value) == 0 && value.authenticated && value.sc) continue;
        if (ble_store_util_delete_peer(&peers[i]) == 0) ++erased;
    }
    if (erased > 0) Log.printf("[BLE] %d pairing(s) without passkey protection erased\n", erased);
}

}  // namespace

void begin() {
    NimBLEDevice::setSecurityAuth(true, true, true);  // bonding, MITM, Secure Connections
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);  // passkey on the OLED
    NimBLEDevice::setDeviceCallbacks(&g_storeGuard);
    ble_hs_cfg.sm_sc_only = 1;
    ble_gatts_set_clt_cfg_perm_flags(BLE_ATT_F_READ | BLE_ATT_F_WRITE | BLE_ATT_F_WRITE_ENC |
                                     BLE_ATT_F_WRITE_AUTHEN);
    eraseUnprotectedBonds();
}

bool advertise() {
    if (ble_gap_adv_active()) return true;
    if (!ble_hs_synced()) return false;
    // Own copies, not NimBLEAdvertising's (its getScanData() returns the
    // advertising data). Sent each time: a host reset clears them.
    NimBLEAdvertisementData data;
    data.setFlags(BLE_HS_ADV_F_DISC_GEN);
    data.setName(cfg::kBleName);
    NimBLEAdvertisementData scan;  // the 128-bit UUID does not fit beside the name
    scan.addServiceUUID(cfg::kServiceUuid);
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    if (!adv->setAdvertisementData(data) || !adv->setScanResponseData(scan)) return false;
    // The address NimBLE uses itself (public): paired devices know the watch
    // by it, and a random one would change at every boot.
    const uint8_t ownAddr = NimBLEDevice::getAddress().getType();
    ble_gap_adv_params params{};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    const int rc = ble_gap_adv_start(ownAddr, nullptr, BLE_HS_FOREVER, &params, onGapEvent, adv);
    return rc == 0 || rc == BLE_HS_EALREADY;
}

uint32_t strayPasskey() {
    Log.println("[BLE] pairing reached the library's handler - refused (passkey not shown)");
    return core::drawPasskey(randomWord);
}

void onConnect(uint16_t connHandle) {
    // Already ours when the link came from advertise(); a link from anywhere
    // else gets it now, or goes.
    if (ble_gap_set_event_cb(connHandle, onGapEvent, NimBLEDevice::getAdvertising()) != 0) {
        drop(connHandle);
        return;
    }
    // A bonded device encrypts at once; a new one is asked to pair.
    int rc = 0;
    if (!NimBLEDevice::startSecurity(connHandle, &rc)) Log.printf("[BLE] security request failed (rc=%d)\n", rc);
}

void onDisconnect(uint16_t connHandle) {
    Lock lock;
    g_gate.ended(connHandle, false);
    g_unsecured.forget(connHandle);
}

void onAuthComplete(const NimBLEConnInfo& info) {
    const uint16_t link = info.getConnHandle();
    const bool ok = secure(info);
    {
        Lock lock;
        g_gate.ended(link, ok);
    }
    const std::string addr = info.getIdAddress().toString();
    if (ok) {
        Log.printf("[BLE] %s: link secured (%s)\n", addr.c_str(), info.isBonded() ? "paired" : "not bonded");
        return;
    }
    if (info.isEncrypted()) {
        // Paired without the passkey (Just Works): such a key proves nothing.
        ble_store_util_delete_peer(info.getIdAddress().getBase());
        Log.printf("[BLE] %s: paired without the passkey - key erased, link dropped\n", addr.c_str());
    } else {
        Log.printf("[BLE] %s: pairing or encryption failed - link dropped\n", addr.c_str());
    }
    drop(link);
}

bool secure(const NimBLEConnInfo& info) { return info.isEncrypted() && info.isAuthenticated(); }

int poll(uint32_t nowMs) {
    NimBLEServer* server = NimBLEDevice::getServer();
    uint16_t unsecured[core::UnsecuredLinks::kCapacity];
    size_t count = 0;
    int secured = 0;
    for (uint16_t h : server->getPeerDevices()) {
        if (secure(server->getPeerInfoByHandle(h))) ++secured;
        else if (count < core::UnsecuredLinks::kCapacity) unsecured[count++] = h;
    }
    core::UnsecuredLinks::Overdue overdue[core::UnsecuredLinks::kCapacity];
    size_t late = 0;
    {
        Lock lock;
        late = g_unsecured.update(unsecured, count, nowMs, cfg::kBleAuthTimeoutMs, overdue);
    }
    for (size_t i = 0; i < late; ++i) {
        if (overdue[i].first) {
            Log.printf("[BLE] link %u not secured within %lu s -> disconnected\n", overdue[i].link,
                       static_cast<unsigned long>(cfg::kBleAuthTimeoutMs / 1000));
        }
        server->disconnect(overdue[i].link);
    }
    return secured;
}

void openPairing(uint32_t nowMs) {
    {
        Lock lock;
        g_gate.open(nowMs);
    }
    Log.printf("[BLE] pairing open for %lu s: pair from the phone or PC, then type the code shown\n",
               static_cast<unsigned long>(cfg::kBlePairWindowMs / 1000));
}

void closePairing() {
    uint16_t link = core::PairingGate::kNoLink;
    {
        Lock lock;
        link = g_gate.close();
    }
    Log.println("[BLE] pairing closed");
    if (link != core::PairingGate::kNoLink) drop(link);
}

bool pairingOpen(uint32_t nowMs, uint32_t& remainingMs) {
    Lock lock;
    remainingMs = g_gate.remainingMs(nowMs);
    return remainingMs > 0;
}

bool passkeyShown(uint32_t nowMs, uint32_t& passkey) {
    Lock lock;
    uint16_t link = core::PairingGate::kNoLink;
    if (!g_gate.prompting(nowMs, link)) return false;
    passkey = g_passkey;
    return true;
}

void printStatus() {
    NimBLEServer* server = NimBLEDevice::getServer();
    uint32_t leftMs = 0;
    char pairing[24] = "closed";
    if (pairingOpen(millis(), leftMs)) {
        snprintf(pairing, sizeof(pairing), "open for %lu s", static_cast<unsigned long>((leftMs + 999) / 1000));
    }
    Log.printf("[BLE] security: passkey pairing (LE Secure Connections), %d device(s) paired, pairing %s\n",
               NimBLEDevice::getNumBonds(), pairing);
    for (uint16_t h : server->getPeerDevices()) {
        const NimBLEConnInfo info = server->getPeerInfoByHandle(h);
        Log.printf("[BLE]   connected %s: %s\n", info.getIdAddress().toString().c_str(),
                   secure(info) ? (info.isBonded() ? "secured, paired" : "secured") : "NOT secured");
    }
}

// Not NimBLEDevice::deleteAllBonds(): its unpair refuses a peer with an
// identity key (phones) while advertising - and drops its link first.
bool forgetAll() {
    ble_addr_t peers[kMaxBonds];
    const int count = bondedPeers(peers);
    bool ok = count >= 0;
    for (int i = 0; i < count; ++i) ok = ble_store_util_delete_peer(&peers[i]) == 0 && ok;
    Log.println(ok ? "[BLE] all pairings erased - devices must pair again (and forget the watch first)"
                   : "[BLE] erasing the pairings failed");
    delay(kLogBeforeDropMs);  // let the reply reach a BLE console before its link goes
    NimBLEServer* server = NimBLEDevice::getServer();
    for (uint16_t h : server->getPeerDevices()) server->disconnect(h);
    return ok;
}

}  // namespace ble_security
