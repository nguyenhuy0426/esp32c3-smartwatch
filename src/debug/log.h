// Console output. Everything the firmware prints goes through Log: to the USB
// serial port and, while a BLE console client is subscribed, to the BLE
// console too (comm/ble_console.h). Use it like Serial: Log.printf(...).
#pragma once

#include <Print.h>

class LogOutput : public Print {
 public:
    size_t write(uint8_t c) override;
    size_t write(const uint8_t* buf, size_t len) override;
    using Print::write;
};

extern LogOutput Log;
