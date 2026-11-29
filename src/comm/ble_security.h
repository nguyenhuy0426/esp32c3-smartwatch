// BLE link security. Every characteristic - vitals, commands, the console -
// and every subscription needs an encrypted link whose key came from passkey
// pairing (MITM protected, LE Secure Connections only: legacy pairing can be
// cracked by anyone who overheard it).
//
// Pairing: the owner opens pairing on the watch (BTN1 held 3 s, or console
// "ble pair") for cfg::kBlePairWindowMs; the watch then shows a fresh random
// 6-digit passkey on the OLED, and the phone or PC asks for it. Seeing the
// screen is the proof of being the owner. One device pairs at a time, and
// pairing one closes the window. Bonds (keys) are kept in NVS, so a paired
// device reconnects without a prompt; the watch asks every new link to
// encrypt at once.
//
// Outside the window a stranger cannot bring up a passkey screen, nor replace
// a stored pairing ("pair again" from a paired address is refused). A pairing
// without a passkey (Just Works) is never accepted: its key is erased at once
// and may not push an owner's pairing out of a full store - only a new
// passkey pairing may replace the oldest one. A link that is not secured
// within cfg::kBleAuthTimeoutMs is dropped.
#pragma once

#include <cstdint>

class NimBLEConnInfo;

namespace ble_security {

void begin();  // after NimBLEDevice::init(), before the GATT server starts

// Starts advertising unless it is on. Always through here, never
// NimBLEDevice::startAdvertising(): every link made from it is handled by
// this module from its very first event, before NimBLE even reports it.
bool advertise();

// From the NimBLE server callbacks (host task).
uint32_t strayPasskey();  // onPassKeyDisplay(): a pairing that bypassed us - never shown
void onConnect(uint16_t connHandle);
void onDisconnect(uint16_t connHandle);
void onAuthComplete(const NimBLEConnInfo& info);

bool secure(const NimBLEConnInfo& info);  // encrypted with a passkey-paired key
// ble::poll(): drops links not secured in time; returns the secured links.
int poll(uint32_t nowMs);

// UI (ui task, safe-mode loop) and console.
void openPairing(uint32_t nowMs);
void closePairing();
bool pairingOpen(uint32_t nowMs, uint32_t& remainingMs);
bool passkeyShown(uint32_t nowMs, uint32_t& passkey);  // the OLED shows it

void printStatus();  // console "ble"
bool forgetAll();    // console "ble forget": erase every bond, drop every link

}  // namespace ble_security
