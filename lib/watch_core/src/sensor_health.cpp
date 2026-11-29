#include "sensor_health.h"

namespace core {

void SensorHealth::onInit(bool ok, uint32_t nowMs) {
    tried_ = true;
    attemptMs_ = nowMs;
    if (!ok) {
        ++failedInits_;
        return;
    }
    failedInits_ = 0;
    if (everOk_ && !ok_) ++recoveries_;
    ok_ = true;
    everOk_ = true;
    runErrors_ = 0;
    lastDataMs_ = nowMs;
}

SensorHealth::Event SensorHealth::onRead(bool ok, int items, uint32_t nowMs) {
    if (!ok_) return Event::None;  // nothing to judge until it is back
    if (!ok) {
        ++errors_;
        return ++runErrors_ >= cfg_.maxErrors ? lose(Loss::BusErrors) : Event::None;
    }
    runErrors_ = 0;
    if (items > 0) {
        lastDataMs_ = nowMs;
        return Event::None;
    }
    const bool silent = cfg_.maxSilentMs > 0 && nowMs - lastDataMs_ >= cfg_.maxSilentMs;
    return silent ? lose(Loss::NoData) : Event::None;
}

bool SensorHealth::retryDue(uint32_t nowMs) const {
    return !ok_ && (!tried_ || nowMs - attemptMs_ >= cfg_.retryMs);
}

SensorHealth::Event SensorHealth::lose(Loss why) {
    ok_ = false;
    tried_ = false;
    failedInits_ = 0;
    lastLoss_ = why;
    ++losses_;
    return Event::Lost;
}

}  // namespace core
