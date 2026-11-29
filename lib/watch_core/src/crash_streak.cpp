#include "crash_streak.h"

namespace core {

namespace {

constexpr uint8_t kMaxStreak = 255;

}  // namespace

uint8_t crashStreakAtBoot(const BootRecord& prev, bool crashed) {
    const uint8_t carried = prev.valid && prev.sameBuild ? prev.streak : 0;
    if (!crashed) return carried;
    // A crash of another build is not this one's: it starts from zero.
    if (prev.valid && !prev.sameBuild) return 0;
    return carried < kMaxStreak ? carried + 1 : kMaxStreak;
}

bool safeModeFor(uint8_t streak, uint8_t threshold) { return streak >= threshold; }

uint8_t crashStreakForRetry(uint8_t streak, uint8_t threshold) {
    const uint8_t below = threshold > 0 ? threshold - 1 : 0;
    return streak > below ? below : streak;
}

}  // namespace core
