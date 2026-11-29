#include "drivers/buttons.h"

#include <Arduino.h>

#include "config.h"

namespace buttons {

namespace {

struct Button {
    volatile bool pressed = false;
    volatile TickType_t lastTick = 0;
};

Button g_switch;
Button g_confirm;
core::PressClassifier g_switchPress{cfg::kBtnLongPressMs};
core::PressClassifier g_confirmPress{cfg::kBtnLongPressMs};

void IRAM_ATTR onEdge(Button& b) {
    const TickType_t now = xTaskGetTickCountFromISR();
    if (now - b.lastTick > pdMS_TO_TICKS(cfg::kBtnDebounceMs)) {
        b.lastTick = now;
        b.pressed = true;
    }
}

void IRAM_ATTR isrSwitch() { onEdge(g_switch); }
void IRAM_ATTR isrConfirm() { onEdge(g_confirm); }

bool take(Button& b) {
    if (!b.pressed) return false;
    b.pressed = false;
    return true;
}

bool held(int pin) { return digitalRead(pin) == LOW; }

}  // namespace

void begin() {
    pinMode(cfg::kBtnSwitchPin, INPUT_PULLUP);
    pinMode(cfg::kBtnConfirmPin, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(cfg::kBtnSwitchPin), isrSwitch, FALLING);
    attachInterrupt(digitalPinToInterrupt(cfg::kBtnConfirmPin), isrConfirm, FALLING);
}

Press pollSwitch(uint32_t nowMs) { return g_switchPress.update(take(g_switch), held(cfg::kBtnSwitchPin), nowMs); }

Press pollConfirm(uint32_t nowMs) {
    return g_confirmPress.update(take(g_confirm), held(cfg::kBtnConfirmPin), nowMs);
}

}  // namespace buttons
