// Wall-clock time kept in software: synced over BLE, then advanced from the
// millisecond tick.
#pragma once

#include <cstdint>

namespace core {

struct DateTime {
    uint16_t year = 2000;
    uint8_t month = 1;
    uint8_t day = 1;
    uint8_t hour = 0;
    uint8_t minute = 0;
    uint8_t second = 0;
};

// Parses "YYYY-MM-DD HH:MM:SS" (trailing characters ignored).
bool parseDateTime(const char* s, DateTime& out);

DateTime addSeconds(const DateTime& dt, uint32_t seconds);

class SoftClock {
public:
    void sync(const DateTime& dt, uint32_t nowMs);
    bool synced() const { return synced_; }
    DateTime now(uint32_t nowMs) const;

private:
    DateTime base_;
    uint32_t baseMs_ = 0;
    bool synced_ = false;
};

}  // namespace core
