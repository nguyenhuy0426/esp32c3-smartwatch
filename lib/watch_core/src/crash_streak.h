// Boot-loop detection: counts the crashes in a row of one firmware build.
//
// The count lives in memory that survives a reset but not a power-on (RTC
// memory on the ESP32). A crash adds one, a clean reset (USB port opened,
// restart command, upload) keeps it, and a power-on or another build starts
// over. The firmware ends a streak itself once it has run long enough
// (debug/diag.h). From `threshold` on, the device boots into safe mode.
#pragma once

#include <cstdint>

namespace core {

// What the previous session left behind.
struct BootRecord {
    bool valid;      // the record survived: not a power-on
    bool sameBuild;  // written by the firmware now running
    uint8_t streak;
};

uint8_t crashStreakAtBoot(const BootRecord& prev, bool crashed);
bool safeModeFor(uint8_t streak, uint8_t threshold);
// Streak to leave safe mode with: the next boot runs normally, and a single
// further crash brings safe mode back.
uint8_t crashStreakForRetry(uint8_t streak, uint8_t threshold);

}  // namespace core
