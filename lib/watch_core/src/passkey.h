// BLE pairing passkey: 6 digits, uniformly distributed. Draws at or above the
// largest multiple of 1 000 000 below 2^32 are discarded - kept, they would
// make the low passkeys slightly more likely.
#pragma once

#include <cstdint>

namespace core {

constexpr uint32_t kPasskeyRange = 1000000;

// random32: a uniform 32-bit random source (on the watch: esp_random()).
uint32_t drawPasskey(uint32_t (*random32)());

}  // namespace core
