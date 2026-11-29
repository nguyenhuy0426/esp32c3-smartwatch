#include "soft_clock.h"

#include <cstring>

namespace core {

namespace {

constexpr uint32_t kSecPerDay = 86400;

bool isLeap(int y) { return (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0); }

int daysInMonth(int y, int m) {
    static const uint8_t kDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    return (m == 2 && isLeap(y)) ? 29 : kDays[m - 1];
}

bool parseNum(const char* s, int len, int& out) {
    out = 0;
    for (int i = 0; i < len; ++i) {
        if (s[i] < '0' || s[i] > '9') return false;
        out = out * 10 + (s[i] - '0');
    }
    return true;
}

// Days since 1970-01-01 (H. Hinnant's civil-date algorithm).
int32_t daysFromCivil(int y, int m, int d) {
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const int yoe = y - era * 400;
    const int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

void civilFromDays(int32_t z, int& y, int& m, int& d) {
    z += 719468;
    const int era = (z >= 0 ? z : z - 146096) / 146097;
    const int doe = z - era * 146097;
    const int yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const int doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const int mp = (5 * doy + 2) / 153;
    d = doy - (153 * mp + 2) / 5 + 1;
    m = mp < 10 ? mp + 3 : mp - 9;
    y = yoe + era * 400 + (m <= 2);
}

}  // namespace

bool parseDateTime(const char* s, DateTime& out) {
    if (!s || std::strlen(s) < 19) return false;
    if (s[4] != '-' || s[7] != '-' || s[10] != ' ' || s[13] != ':' || s[16] != ':') return false;
    int y, mo, d, h, mi, se;
    if (!parseNum(s, 4, y) || !parseNum(s + 5, 2, mo) || !parseNum(s + 8, 2, d) ||
        !parseNum(s + 11, 2, h) || !parseNum(s + 14, 2, mi) || !parseNum(s + 17, 2, se)) {
        return false;
    }
    if (mo < 1 || mo > 12 || d < 1 || d > daysInMonth(y, mo)) return false;
    if (h > 23 || mi > 59 || se > 59) return false;
    out.year = static_cast<uint16_t>(y);
    out.month = static_cast<uint8_t>(mo);
    out.day = static_cast<uint8_t>(d);
    out.hour = static_cast<uint8_t>(h);
    out.minute = static_cast<uint8_t>(mi);
    out.second = static_cast<uint8_t>(se);
    return true;
}

DateTime addSeconds(const DateTime& dt, uint32_t seconds) {
    const uint64_t secOfDay = dt.hour * 3600u + dt.minute * 60u + dt.second + uint64_t{seconds};
    const int32_t days = daysFromCivil(dt.year, dt.month, dt.day) + static_cast<int32_t>(secOfDay / kSecPerDay);
    const uint32_t rem = static_cast<uint32_t>(secOfDay % kSecPerDay);
    int y, m, d;
    civilFromDays(days, y, m, d);
    DateTime out;
    out.year = static_cast<uint16_t>(y);
    out.month = static_cast<uint8_t>(m);
    out.day = static_cast<uint8_t>(d);
    out.hour = static_cast<uint8_t>(rem / 3600);
    out.minute = static_cast<uint8_t>((rem % 3600) / 60);
    out.second = static_cast<uint8_t>(rem % 60);
    return out;
}

void SoftClock::sync(const DateTime& dt, uint32_t nowMs) {
    base_ = dt;
    baseMs_ = nowMs;
    synced_ = true;
}

DateTime SoftClock::now(uint32_t nowMs) const {
    return addSeconds(base_, (nowMs - baseMs_) / 1000);
}

}  // namespace core
