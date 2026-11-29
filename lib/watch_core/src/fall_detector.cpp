#include "fall_detector.h"

namespace core {

bool FallDetector::update(float magG, uint32_t nowMs) {
    bool detected = false;
    switch (phase_) {
        case Phase::Idle:
            if (magG < cfg_.freeFallG) {
                phase_ = Phase::FreeFall;
                freeFallMs_ = nowMs;
            }
            break;
        case Phase::FreeFall:
            if (nowMs - freeFallMs_ > cfg_.windowMs) {
                phase_ = Phase::Idle;
            } else if (magG > cfg_.impactG) {
                raise(nowMs);
                phase_ = Phase::Idle;
                detected = true;
            }
            break;
    }
    if (alert_ && nowMs - alertMs_ > cfg_.alertMs) alert_ = false;
    return detected;
}

void FallDetector::raise(uint32_t nowMs) {
    alert_ = true;
    alertMs_ = nowMs;
}

void FallDetector::clear() {
    alert_ = false;
    phase_ = Phase::Idle;
}

}  // namespace core
