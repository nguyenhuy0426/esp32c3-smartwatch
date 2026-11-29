// BLE console: the serial console over Bluetooth LE, as a Nordic UART Service
// (works with ble-serial, nRF Connect/Toolbox, Web Bluetooth terminals):
//   RX  6e400002-...  WRITE | WRITE_NR  console input (commands)
//   TX  6e400003-...  NOTIFY            console output (everything Log prints)
// The client that subscribed last gets the output. Output that does not fit
// the link is dropped and reported to that client, never queued forever.
// Both need a passkey-paired, encrypted link (comm/ble_security.h): the
// console trusts its input as it trusts USB, passwords included.
#pragma once

#include <cstddef>
#include <cstdint>

class NimBLEServer;

namespace ble_console {

void begin(NimBLEServer* server);  // from ble::begin(), before server->start()
void onDisconnect(uint16_t connHandle);

void write(const uint8_t* data, size_t len);  // from Log; no-op without a client
size_t read(char* buf, size_t max);           // console input, never blocks
bool active();                                // a client is subscribed

}  // namespace ble_console
