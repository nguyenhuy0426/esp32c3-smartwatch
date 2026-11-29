#include "drivers/i2c_bus.h"

#include <Arduino.h>
#include <Wire.h>
#include <freertos/semphr.h>

#include "config.h"
#include "debug/log.h"

namespace i2c {

namespace {

SemaphoreHandle_t g_busMutex = nullptr;

constexpr uint32_t kSettleUs = 50;   // a released line settles through the ~45 kOhm internal pull
constexpr uint32_t kHalfClockUs = 5;  // recovery clock ~100 kHz
constexpr int kRecoveryClocks = 9;    // one byte + ACK
constexpr uint8_t kOpenDrainPullup = OUTPUT_OPEN_DRAIN | PULLUP;

enum class Line : uint8_t { PulledUp, Weak, HeldLow };

const char* lineName(Line l) {
    switch (l) {
        case Line::PulledUp: return "pulled up";
        case Line::Weak: return "WEAK (no external pull-up to 3.3 V found)";
        default: return "HELD LOW";
    }
}

// Reads a released line with the internal pull-up, then the pull-down: only
// an external pull-up keeps it high against the pull-down.
Line probeLine(int pin) {
    pinMode(pin, INPUT_PULLUP);
    delayMicroseconds(kSettleUs);
    if (digitalRead(pin) == LOW) return Line::HeldLow;
    pinMode(pin, INPUT_PULLDOWN);
    delayMicroseconds(kSettleUs);
    const bool high = digitalRead(pin) == HIGH;
    pinMode(pin, INPUT_PULLUP);
    return high ? Line::PulledUp : Line::Weak;
}

void halfClock() { delayMicroseconds(kHalfClockUs); }

// Sets the output latch high before enabling the driver: otherwise the pin
// briefly pulls low, which is a stray clock (SCL) or START (SDA).
void openDrainHigh(int pin) {
    digitalWrite(pin, HIGH);
    pinMode(pin, kOpenDrainPullup);
}

// Clocks out a slave that holds SDA low. As in Linux's
// i2c_generic_scl_recovery, SDA follows SCL so every clock ends in a STOP
// attempt: stopping at the first high SDA instead would leave a slave that
// was only sending a '1' bit, and its next '0' would block the STOP.
// Returns the clocks needed, or -1 if SDA stays low.
int releaseSda() {
    const int sda = cfg::kI2cSda, scl = cfg::kI2cScl;
    openDrainHigh(scl);
    openDrainHigh(sda);
    int clocks = -1;
    for (int i = 1; i <= kRecoveryClocks && clocks < 0; ++i) {
        digitalWrite(scl, LOW);
        digitalWrite(sda, LOW);
        halfClock();
        digitalWrite(scl, HIGH);
        halfClock();
        digitalWrite(sda, HIGH);  // STOP, unless the slave still drives a 0
        halfClock();
        if (digitalRead(sda) == HIGH) clocks = i;
    }
    pinMode(sda, INPUT_PULLUP);
    pinMode(scl, INPUT_PULLUP);
    return clocks;
}

BusState releaseBus(bool report) {
    const Line scl = probeLine(cfg::kI2cScl);
    const Line sda = probeLine(cfg::kI2cSda);
    if (report) Log.printf("[I2C] idle lines: SDA %s, SCL %s\n", lineName(sda), lineName(scl));
    if (scl == Line::HeldLow) {
        Log.println("[I2C] SCL held low: short to GND, or a module without power clamps it - check VCC/GND");
        return BusState::Stuck;
    }
    if (sda != Line::HeldLow) return BusState::Idle;
    const int clocks = releaseSda();
    if (clocks < 0) {
        Log.println("[I2C] SDA still low after 9 clocks: short to GND, or a module without power - check VCC/GND");
        return BusState::Stuck;
    }
    Log.printf("[I2C] SDA was held by a slave cut off mid-transfer: released after %d clock(s)\n", clocks);
    return BusState::Released;
}

void startController() {
    Wire.begin(cfg::kI2cSda, cfg::kI2cScl);
    Wire.setClock(cfg::kI2cClockHz);
    Wire.setTimeOut(cfg::kI2cTimeoutMs);
}

// ── self-test ────────────────────────────────────────────────────────────────

constexpr int kTestTransfers = 200;
constexpr int kTestGiveUp = 20;  // consecutive failures: device is not there
constexpr uint32_t kTestLockMs = 50;
constexpr uint32_t kTestClocks[] = {100000, 400000};

struct Probe {
    const char* name;
    uint8_t addr;
    int reg;         // < 0: address ACK only
    uint8_t expect;  // ID register value
};

struct Tally {
    int ok = 0, nack = 0, timeout = 0, other = 0, shortRead = 0, wrong = 0;
};

uint8_t transfer(const Probe& p, uint32_t clockHz, uint8_t& val) {
    Guard bus(kTestLockMs);
    if (!bus.ok()) return kTimeout;
    Wire.setClock(clockHz);  // the OLED driver changes the clock after each frame
    if (p.reg < 0) {
        Wire.beginTransmission(p.addr);
        return Wire.endTransmission();
    }
    return readRegister(p.addr, static_cast<uint8_t>(p.reg), val);
}

Tally runProbe(const Probe& p, uint32_t clockHz, void (*feed)()) {
    Tally t;
    int failRun = 0;
    for (int i = 0; i < kTestTransfers && failRun < kTestGiveUp; ++i) {
        uint8_t val = 0;
        const uint8_t err = transfer(p, clockHz, val);
        if (err == kOk && (p.reg < 0 || val == p.expect)) ++t.ok;
        else if (err == kOk) ++t.wrong;
        else if (err == kNack || err == 3) ++t.nack;
        else if (err == kTimeout) ++t.timeout;
        else if (err == kShortRead) ++t.shortRead;
        else ++t.other;
        failRun = (err == kOk) ? 0 : failRun + 1;
        if (feed && i % 20 == 0) feed();
    }
    return t;
}

}  // namespace

BusState begin() {
    g_busMutex = xSemaphoreCreateMutex();
    configASSERT(g_busMutex);
    const BusState state = releaseBus(true);
    startController();
    return state;
}

BusState recover() {
    Wire.end();
    const BusState state = releaseBus(false);
    startController();
    return state;
}

const char* busStateName(BusState s) {
    switch (s) {
        case BusState::Idle: return "idle";
        case BusState::Released: return "stuck, released";
        default: return "STUCK";
    }
}

const char* errorName(uint8_t code) {
    switch (code) {
        case kOk: return "none";
        case 1: return "data too long";
        case kNack: return "no ACK (device did not answer)";
        case 3: return "NACK on data";
        case 4: return "bus error";
        case kTimeout: return "timeout (bus busy or held low)";
        case kShortRead: return "short read";
        case kWrongId: return "unexpected device ID";
        case kNotApplied: return "settings did not take (read back differs)";
        default: return "unknown";
    }
}

uint8_t readRegister(uint8_t addr, uint8_t reg, uint8_t& val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    const uint8_t err = Wire.endTransmission();
    if (err != kOk) return err;
    if (Wire.requestFrom(addr, static_cast<size_t>(1)) != 1) return kShortRead;
    val = static_cast<uint8_t>(Wire.read());
    return kOk;
}

bool lock(uint32_t timeoutMs) {
    return xSemaphoreTake(g_busMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

void unlock() { xSemaphoreGive(g_busMutex); }

void scan() {
    Guard bus(100);
    if (!bus.ok()) return;
    Log.println("[I2C] Scanning...");
    int found = 0;
    for (uint8_t addr = 1; addr < 127; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Log.printf("  [I2C] Device at 0x%02X\n", addr);
            ++found;
        }
    }
    Log.printf("  [I2C] %d device(s)\n", found);
}

void selfTest(void (*feed)()) {
    Probe probes[] = {
        {"MAX30102", 0x57, 0xFF, 0x15},  // PART_ID
        {"MPU6050", cfg::kMpuAddr, 0x75, 0},  // WHO_AM_I: MPU6050 0x68, MPU6500 0x70
        {"OLED", cfg::kOledAddr, -1, 0},
    };
    uint8_t id = 0;
    probes[1].expect = transfer(probes[1], kTestClocks[0], id) == kOk ? id : 0;

    Log.printf("[I2C] self-test: %d transfers per device and clock\n", kTestTransfers);
    Log.println("  clock  device      ok  no-ack  timeout  other  short  wrong-id");
    for (uint32_t hz : kTestClocks) {
        for (const Probe& p : probes) {
            const Tally t = runProbe(p, hz, feed);
            Log.printf("  %3luk   %-8s  %4d  %6d  %7d  %5d  %5d  %8d\n", static_cast<unsigned long>(hz / 1000),
                       p.name, t.ok, t.nack, t.timeout, t.other, t.shortRead, t.wrong);
        }
    }
    Guard bus(kTestLockMs);
    if (bus.ok()) Wire.setClock(cfg::kI2cClockHz);
}

}  // namespace i2c
