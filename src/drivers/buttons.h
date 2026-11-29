// Two push buttons (active LOW, internal pull-up), debounced in the ISR.
// Each press is classified (core::PressClassifier): a short press is
// reported on release, a long one (cfg::kBtnLongPressMs) while still held.
#pragma once

#include <cstdint>

#include "press_classifier.h"

namespace buttons {

using Press = core::PressClassifier::Press;

void begin();

// Poll often (each ui period); each press is reported once.
Press pollSwitch(uint32_t nowMs);   // BTN1
Press pollConfirm(uint32_t nowMs);  // BTN2

}  // namespace buttons
