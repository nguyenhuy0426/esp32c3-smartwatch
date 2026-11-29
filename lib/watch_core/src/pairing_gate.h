// Who may pair with the watch (BLE passkey pairing, comm/ble_security.h).
//
// A new phone or PC may pair only while the owner has opened pairing on the
// watch itself, and only one at a time: the passkey on the screen belongs to
// that one link. Pairing a device closes the window again. Outside it nobody
// can bring up a passkey screen, and a stranger's attempts end before they
// touch the stored pairings.
#pragma once

#include <cstdint>

namespace core {

struct PairingGateConfig {
    uint32_t windowMs = 120000;  // open this long
    // Longest a passkey stays on the screen when its pairing never reports an
    // end (the BLE host gives up on an idle pairing after 30 s).
    uint32_t promptMs = 60000;
};

class PairingGate {
 public:
    static constexpr uint16_t kNoLink = 0xFFFF;

    explicit PairingGate(const PairingGateConfig& c = PairingGateConfig{}) : cfg_(c) {}

    // The calls taking nowMs also retire an expired window or passkey for
    // good, so neither comes back when millis() wraps (49.7 days).
    void open(uint32_t nowMs);
    // Closes the window and takes down the passkey; returns the link that
    // was pairing (kNoLink if none), for the caller to drop.
    uint16_t close();
    bool isOpen(uint32_t nowMs);
    uint32_t remainingMs(uint32_t nowMs);  // 0 when closed

    // A passkey is to be shown for this link: allowed while the window is
    // open and no other link's passkey is on the screen.
    bool admit(uint16_t link, uint32_t nowMs);
    // The link's pairing or encryption finished - with a passkey-protected
    // key (paired) or not - or the link dropped. Pairing the admitted link
    // closes the window; other links (a paired device reconnecting) do not.
    void ended(uint16_t link, bool paired);
    // A passkey is on the screen, for this link.
    bool prompting(uint32_t nowMs, uint16_t& link);

 private:
    void expire(uint32_t nowMs);

    PairingGateConfig cfg_;
    bool open_ = false;
    uint32_t openedMs_ = 0;
    uint16_t link_ = kNoLink;
    uint32_t promptSinceMs_ = 0;
};

}  // namespace core
