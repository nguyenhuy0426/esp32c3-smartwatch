#include "firmware_trial.h"

namespace core {

FirmwareTrial::Verdict FirmwareTrial::update(uint32_t nowMs, bool healthy) {
    if (!healthy) {
        healthy_ = false;
    } else if (!healthy_) {
        healthy_ = true;
        healthySinceMs_ = nowMs;
    }
    if (healthy_ && nowMs - healthySinceMs_ >= cfg_.confirmMs) return Verdict::Confirm;
    if (nowMs >= cfg_.deadlineMs) return Verdict::Rollback;
    return Verdict::Pending;
}

}  // namespace core
