// Trial of firmware that just arrived over the air: decides whether it may
// stay or the bootloader must return to the previous one.
//
// It is confirmed once the device has been healthy - every task alive and the
// OTA listener reachable again, so the next update can still come over the
// air - for confirmMs in a row. If that has not happened by deadlineMs after
// boot, it is rolled back. A crash or reset before a verdict rolls it back
// too (the bootloader does that on its own).
#pragma once

#include <cstdint>

namespace core {

struct FirmwareTrialConfig {
    uint32_t confirmMs = 15000;   // healthy this long in a row
    uint32_t deadlineMs = 90000;  // since boot
};

class FirmwareTrial {
 public:
    enum class Verdict : uint8_t { Pending, Confirm, Rollback };

    explicit FirmwareTrial(const FirmwareTrialConfig& c = FirmwareTrialConfig{}) : cfg_(c) {}

    // nowMs: time since boot.
    Verdict update(uint32_t nowMs, bool healthy);

 private:
    FirmwareTrialConfig cfg_;
    bool healthy_ = false;
    uint32_t healthySinceMs_ = 0;
};

}  // namespace core
