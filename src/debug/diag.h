// Fault diagnostics that survive a reset, the watchdogs that turn every hang
// into a reboot, and safe mode for a firmware that keeps crashing.
//
// A record in RTC memory (kept across every reset except power-on) holds the
// boot stage, per-task heartbeats and per-device I2C error counts. At boot the
// reset reason is printed together with what the previous session recorded, so
// a brownout (supply sag), a watchdog reset (a stalled task) and a crash can be
// told apart from a plain unplug (power-on reset).
//
// Watchdogs:
//   setup()         task watchdog (5 s) from begin() to setupDone(); stage() feeds it
//   ppg, imu, ui    task watchdog (5 s, panic): watch() once, alive() every loop
//   ota, ble        soft watchdog: poll() restarts the chip when the heartbeat is
//                   30 s old - longer than the task watchdog, as an upload blocks
//                   the ota task for seconds. ble is the NimBLE host task, which
//                   stamps it when it handles a probe (comm/ble_service.h)
//   interrupts off  interrupt watchdog (300 ms, ESP-IDF)
// A panic, stack overflow or brownout also resets the chip (ESP-IDF).
//
// Safe mode (core::crashStreakAtBoot): cfg::kSafeModeCrashes crashes or
// watchdog resets in a row, each before the firmware has run cfg::kStableRunMs,
// make the next boot skip the sensors and tasks and keep only the consoles and
// WiFi maintenance mode, so a fixed firmware can still be uploaded. Brownouts
// and clean resets do not count; a power-on or a new build starts over.
#pragma once

#include <cstdint>

#include "drivers/i2c_bus.h"

namespace diag {

enum class Stage : uint8_t { Boot, I2c, Display, Ble, Sensors, Tasks, Running, Count };
enum class Task : uint8_t { Ppg, Imu, Ui, Ota, Ble, Count };  // Ota, Ble: soft watchdog
enum class Dev : uint8_t { Ppg, Imu, Oled, Count };

void begin();      // first thing in setup(); setup() is watched from here ...
void setupDone();  // ... to here, the last thing in setup()
void feedSetup();  // setup(): around a long but healthy step; safe mode: every loop()
bool safeMode();   // this boot runs in safe mode (decided by begin())
// Restart on purpose (console "reboot", the safe-mode retry). Leaves safe
// mode: the next boot runs normally, but one more crash brings it back.
[[noreturn]] void restart(const char* why);
void stage(Stage s);
void bootBus(i2c::BusState s);  // what i2c::begin() found

void watch(Task t);    // from the task itself, before its loop
void unwatch(Task t);  // Ota only, when the task ends
void alive(Task t);    // every loop: feed the watchdog, stamp the heartbeat
bool tasksAlive(uint32_t maxAgeMs);  // ppg, imu and ui have a heartbeat this recent
// Every loop of the ui task (safe mode: loop()): the soft watchdog, and the
// end of a crash streak once the firmware has run cfg::kStableRunMs.
void poll();

// Counts a failed transfer (Wire error code, see i2c::errorName) and logs it,
// at most once per second per device.
void i2cError(Dev d, uint8_t code);
void sensorLost(Dev d, const char* why);
void sensorRecovered(Dev d);

void printStatus();  // console "diag"

// Console "ppgglitch": ask the PPG task to reset the MAX30102 as a supply
// glitch would, to check that it recovers on its own.
void requestPpgGlitch();
bool takePpgGlitchRequest();

// Console "hangtest": provoke a hang to check that a watchdog recovers it.
//   Ppg, Imu, Ui, Ota, Ble  that task blocks forever at its next alive()
//   Spin                    the caller busy-loops at top priority, starving every task
//   Irq                     the caller busy-loops with interrupts off
//   Setup                   restarts; the next boot hangs in setup() (once)
enum class Hang : uint8_t { Ppg, Imu, Ui, Ota, Ble, Spin, Irq, Setup };
bool parseHang(const char* name, Hang& h);
bool provokeHang(Hang h);  // false: that task is not running (ota while WiFi is off)

}  // namespace diag
