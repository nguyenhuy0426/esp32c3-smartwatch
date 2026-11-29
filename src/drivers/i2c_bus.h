// Shared I2C bus: every transaction must hold the bus lock.
//
// begin() checks the idle bus before starting the controller. A slave that
// was in the middle of sending when the ESP32 reset (USB reset, upload,
// brownout) keeps driving SDA low and blocks every transfer, until it is
// clocked out: up to 9 SCL pulses, then a STOP.
#pragma once

#include <cstdint>

namespace i2c {

// Wire error codes (endTransmission) plus one of ours.
constexpr uint8_t kOk = 0;
constexpr uint8_t kNack = 2;
constexpr uint8_t kTimeout = 5;
constexpr uint8_t kShortRead = 6;  // requestFrom returned fewer bytes
constexpr uint8_t kWrongId = 7;    // answered, but not the expected chip
constexpr uint8_t kNotApplied = 8;  // settings written, but read back different

// State of the bus found before (re)starting the controller.
enum class BusState : uint8_t {
    Idle,      // both lines high
    Released,  // a slave held SDA low and was clocked free
    Stuck,     // a line stays low: short, or a module without power
};

BusState begin();
void scan();
// Restarts the controller after releasing a stuck bus. Caller holds the lock.
BusState recover();
const char* busStateName(BusState s);
const char* errorName(uint8_t code);

// Register access with the Wire error code (kOk on success). Caller holds the lock.
uint8_t readRegister(uint8_t addr, uint8_t reg, uint8_t& val);

// Console "i2ctest": reads each sensor's ID register many times at 100 and
// 400 kHz and tabulates the failures. Errors only at 400 kHz mean slow edges
// (weak pull-ups, long wires); errors at both speeds mean a loose contact or
// supply problem. `feed` keeps the caller's watchdog fed during the test.
void selfTest(void (*feed)());

bool lock(uint32_t timeoutMs);
void unlock();

// RAII bus lock: check ok() before touching the bus.
class Guard {
public:
    explicit Guard(uint32_t timeoutMs) : ok_(lock(timeoutMs)) {}
    ~Guard() {
        if (ok_) unlock();
    }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;
    bool ok() const { return ok_; }

private:
    bool ok_;
};

}  // namespace i2c
