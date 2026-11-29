#include "press_classifier.h"

namespace core {

PressClassifier::Press PressClassifier::update(bool pressed, bool down, uint32_t nowMs) {
    switch (state_) {
        case State::Idle:
            if (!pressed) return Press::None;
            if (!down) return Press::Short;  // pressed and released between two calls
            state_ = State::Down;
            sinceMs_ = nowMs;
            return Press::None;
        case State::Down:
            if (!down) {
                state_ = State::Idle;
                return Press::Short;
            }
            if (nowMs - sinceMs_ < holdMs_) return Press::None;
            state_ = State::Reported;
            return Press::Long;
        case State::Reported:
            if (!down) state_ = State::Idle;
            return Press::None;
    }
    return Press::None;
}

}  // namespace core
