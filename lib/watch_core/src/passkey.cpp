#include "passkey.h"

namespace core {

namespace {

constexpr uint32_t kDrawLimit = (UINT32_MAX / kPasskeyRange) * kPasskeyRange;

}  // namespace

uint32_t drawPasskey(uint32_t (*random32)()) {
    uint32_t r = 0;
    do {
        r = random32();
    } while (r >= kDrawLimit);
    return r % kPasskeyRange;
}

}  // namespace core
