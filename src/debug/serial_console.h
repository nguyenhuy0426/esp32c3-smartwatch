// Console over USB serial and BLE (comm/ble_console.h). Commands (newline
// terminated), output through Log (debug/log.h):
//   help | stats | raw | quiet | scan | site [wrist|finger]
//   diag       reset reason, I2C error counts, task heartbeats (debug/diag.h)
//   i2ctest    I2C error rate per device at 100 and 400 kHz
//   ppgglitch  reset the MAX30102 as a supply glitch would (recovery check)
//   oledglitch switch the OLED off as a supply glitch would (ui/display.h)
//   hangtest <ppg|imu|ui|ota|ble|spin|irq|setup>  provoke a hang; a watchdog
//              must restart the watch (debug/diag.h)
//   reboot     restart; leaves safe mode
//   ble [forget]          paired devices and links; erase every pairing (comm/ble_security.h)
//   ota [on|off]          WiFi maintenance mode for uploads (comm/wifi_ota.h)
//   ota pass <password>   OTA upload password
//   wifi ssid <name>      WiFi network for maintenance mode
//   wifi pass <password>  its password; wifi forget erases all three
// USB and the BLE console are equally trusted: the BLE console only works
// over a passkey-paired, encrypted link.
// "raw" streams every PPG sample as CSV for offline algorithm work
// (see tools/capture.py), "stats" prints one line per estimation cycle.
#pragma once

#include <cstdint>

#include "ppg_pipeline.h"
#include "site_profile.h"

namespace console {

enum class Mode : uint8_t { Quiet, Stats, Raw };

void begin();
void poll();
Mode mode();

void printRaw(uint32_t index, uint32_t ms, const ppg::PpgSample& s);
// site: the calibration the pipeline actually ran with for this estimate.
void printStats(uint32_t ms, const ppg::PpgOutput& o, ppg::Site site, uint8_t ledIr, uint8_t ledRed,
                float fsActual, uint32_t overflows, uint32_t estimateUs);

}  // namespace console
