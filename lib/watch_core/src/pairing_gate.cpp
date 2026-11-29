#include "pairing_gate.h"

namespace core {

namespace {

constexpr uint32_t kHalfRange = 0x80000000u;

// Time since a stamp. A stamp ahead of nowMs (taken on another task a moment
// after the caller read the clock) is not a wrapped-around period: age 0.
uint32_t ageSince(uint32_t stampMs, uint32_t nowMs) {
    const uint32_t age = nowMs - stampMs;
    return age < kHalfRange ? age : 0;
}

}  // namespace

void PairingGate::expire(uint32_t nowMs) {
    if (open_ && ageSince(openedMs_, nowMs) >= cfg_.windowMs) open_ = false;
    if (link_ != kNoLink && ageSince(promptSinceMs_, nowMs) >= cfg_.promptMs) link_ = kNoLink;
}

void PairingGate::open(uint32_t nowMs) {
    expire(nowMs);
    open_ = true;
    openedMs_ = nowMs;
}

uint16_t PairingGate::close() {
    const uint16_t link = link_;
    open_ = false;
    link_ = kNoLink;
    return link;
}

bool PairingGate::isOpen(uint32_t nowMs) {
    expire(nowMs);
    return open_;
}

uint32_t PairingGate::remainingMs(uint32_t nowMs) {
    return isOpen(nowMs) ? cfg_.windowMs - ageSince(openedMs_, nowMs) : 0;
}

bool PairingGate::admit(uint16_t link, uint32_t nowMs) {
    expire(nowMs);
    if (!open_) return false;
    if (link_ != kNoLink && link_ != link) return false;
    link_ = link;
    promptSinceMs_ = nowMs;
    return true;
}

void PairingGate::ended(uint16_t link, bool paired) {
    if (link == kNoLink || link != link_) return;
    link_ = kNoLink;
    if (paired) open_ = false;
}

bool PairingGate::prompting(uint32_t nowMs, uint16_t& link) {
    expire(nowMs);
    if (link_ == kNoLink) return false;
    link = link_;
    return true;
}

}  // namespace core
