// One push button: a short press, reported when it is released, or a long
// one, reported as soon as the button has been held holdMs - and then nothing
// more until it is released.
#pragma once

#include <cstdint>

namespace core {

class PressClassifier {
 public:
    enum class Press : uint8_t { None, Short, Long };

    explicit PressClassifier(uint32_t holdMs) : holdMs_(holdMs) {}

    // pressed: the button went down since the last call (a debounced edge,
    // so a tap shorter than the polling period still counts); down: it is
    // held now. A button held without an edge (e.g. since boot) is ignored.
    Press update(bool pressed, bool down, uint32_t nowMs);

 private:
    enum class State : uint8_t { Idle, Down, Reported };

    uint32_t holdMs_;
    State state_ = State::Idle;
    uint32_t sinceMs_ = 0;
};

}  // namespace core
