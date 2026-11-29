// BLE GATT service (NimBLE). Every characteristic needs a passkey-paired,
// encrypted link (comm/ble_security.h). v1.x fields keep their place; new ones
// are appended:
//   MPU      ...26a8  READ|NOTIFY  "M:v1|v2|...|v8"  accel magnitudes (g)
//   Health   ...26aa  READ|NOTIFY  "B:<bpm>,S:<spo2>,F:<0/1>,FALL:<0/1>,PI:<pi %>,MOV:<0/1/2>"
//   Command  ...26a9  WRITE        "FALL:YES" | "FALL:NO" | "RESET" | "SITE:WRIST" | "SITE:FINGER"
//   Datetime ...26ab  WRITE        "YYYY-MM-DD HH:MM:SS"
// A second service carries the serial console (comm/ble_console.h).
//
// Self-checks, from poll():
//   host     the NimBLE host task runs inside the library, out of reach of the
//            task watchdog. A probe event posted to its queue every second
//            stamps its heartbeat when handled; diag's soft watchdog restarts
//            the chip when that stops for 30 s (debug/diag.h). Not in safe
//            mode, where a restart would cut off the WiFi upload path.
//   advertising  must be on while a client can still join. When a restart of
//            it failed (or the stack dropped it), it is restarted, so the
//            phone app can always reconnect.
#pragma once

#include <cstdint>

struct Vitals;

namespace ble {

void begin();
void poll(uint32_t nowMs);  // every loop of the ui task (safe mode: loop())
bool connected();
void sendMotion(const float* mags, int count);
void sendHealth(const Vitals& v, bool fall);

}  // namespace ble
