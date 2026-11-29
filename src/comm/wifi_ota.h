// WiFi maintenance mode: joins the WiFi network stored in NVS and accepts
// password-protected firmware uploads over the air (ArduinoOTA: espota.py on
// UDP 3232, announced by mDNS as smartwatch.local):
//   pio run -t upload --upload-port smartwatch.local     (tools/ota_upload.py)
// WiFi is off by default - it costs power and its transmit bursts disturb the
// PPG - and starts on demand ("ota on" on the console, or BTN2 held 3 s). It
// switches itself off after 10 minutes without an upload.
//
// Rollback: the first boot after an over-the-air update starts maintenance
// mode by itself and keeps the new firmware only once every task is alive and
// the OTA listener is back on WiFi for 15 s (core::FirmwareTrial). Otherwise -
// or after a crash or reset before that - the bootloader returns to the
// previous firmware, within 90 s; a timer started at the top of setup()
// enforces that even if setup() or the OTA task hangs. Opening the USB port
// resets the chip, so it must stay closed during that window.
//
// Safe mode (debug/diag.h) keeps maintenance mode on - rejoining the network
// by itself - so a fixed firmware can be uploaded without USB.
//
// The WiFi and OTA passwords live in NVS, are set from the console (USB, or
// BLE over a paired, encrypted link; debug/serial_console.h) and are never
// printed.
#pragma once

#include <cstdint>

namespace ota {

enum class Start : uint8_t { Started, AlreadyOn, Stopping, NoNetwork, NoOtaPassword, Failed };

void armTrial();  // start of setup(): a freshly updated firmware goes on trial
void begin();     // end of setup(): starts maintenance mode for that trial
void beginSafeMode();  // instead of begin(): on until the next reboot
Start start();    // console "ota on"; when already on, restarts the idle timer
bool stop();      // console "ota off"; refused (false) on trial or in safe mode
bool uploading();  // a firmware upload is in progress
void printStatus();  // console "ota" / "wifi"
const char* startName(Start s);

bool setNetwork(const char* ssid);
bool setNetworkPassword(const char* password);  // "" for an open network
bool setOtaPassword(const char* password);
bool forget();  // erases all three

}  // namespace ota
