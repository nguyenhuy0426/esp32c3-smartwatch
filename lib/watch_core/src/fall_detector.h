// Free-fall followed by impact => fall. Accelerometer magnitude in g.
#pragma once

#include <cstdint>

namespace core {

struct FallConfig {
    float freeFallG = 0.4f;
    float impactG = 2.5f;
    uint32_t windowMs = 500;   // max free-fall -> impact delay
    uint32_t alertMs = 5000;   // alert auto-clears after this
};

class FallDetector {
public:
    explicit FallDetector(const FallConfig& cfg = FallConfig()) : cfg_(cfg) {}

    // Returns true on the sample where a new fall is detected.
    bool update(float magG, uint32_t nowMs);

    void raise(uint32_t nowMs);  // external alert (e.g. from the phone)
    void clear();

    bool alert() const { return alert_; }

private:
    enum class Phase { Idle, FreeFall };

    FallConfig cfg_;
    Phase phase_ = Phase::Idle;
    uint32_t freeFallMs_ = 0;
    bool alert_ = false;
    uint32_t alertMs_ = 0;
};

}  // namespace core
