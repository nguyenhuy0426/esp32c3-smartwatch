// SSD1306 128x64 OLED: three layouts (overview, heart rate, fall detection).
//
// Self-repair: a supply dip or ESD can reset the controller (screen dark until
// the next boot) and a disturbed bus transfer can garble its settings, while
// the rest of the watch runs on. maintain() sends the whole configuration
// again every cfg::kOledRefreshMs - harmless to a healthy controller - and,
// when the controller had stopped answering or reports its display off, the
// frame too. Those events are logged and counted under diag "OLED".
#pragma once

#include <cstdint>

#include "app_state.h"

namespace display {

bool begin();
void showMessage(const char* line1, const char* line2);
void render(const AppState& s, uint32_t nowMs);
void maintain(uint32_t nowMs);  // every loop of the ui task (safe mode: loop())
// BLE pairing, in place of the normal screen: open and waiting for a device,
// then the passkey for it.
void showPairingOpen(uint32_t remainingMs);
void showPasskey(uint32_t passkey);
// Console "oledglitch": switch the display off and reset its addressing mode
// as a supply glitch would; maintain() must bring it back.
void provokeGlitch();

}  // namespace display
