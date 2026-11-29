#include "debug/log.h"

#include <Arduino.h>

#include "comm/ble_console.h"

LogOutput Log;

size_t LogOutput::write(uint8_t c) { return write(&c, 1); }

// Reports the whole buffer as written even if the USB host is not reading:
// a sink that lags must not make the caller retry.
size_t LogOutput::write(const uint8_t* buf, size_t len) {
    ble_console::write(buf, len);
    Serial.write(buf, len);
    return len;
}
