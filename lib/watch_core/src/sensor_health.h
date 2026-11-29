// Health of a sensor on the shared I2C bus: decides when it is lost and when
// to try to bring it back.
//
// A sensor is lost after `maxErrors` bus errors in a row, or - for one that
// streams data (maxSilentMs > 0) - when reads succeed but nothing arrived for
// maxSilentMs. The second case is a supply glitch: the MAX30102 comes back in
// its power-on state, still answers on the bus, but no longer samples.
// Isolated errors (a disturbed transfer) are tolerated. While lost, a retry is
// due at once and then every retryMs until an initialisation succeeds.
#pragma once

#include <cstdint>

namespace core {

struct SensorHealthConfig {
    uint32_t maxErrors = 5;     // consecutive bus errors
    uint32_t maxSilentMs = 0;   // 0: not a streaming sensor
    uint32_t retryMs = 1000;
};

class SensorHealth {
public:
    enum class Event : uint8_t { None, Lost };
    enum class Loss : uint8_t { None, BusErrors, NoData };

    explicit SensorHealth(const SensorHealthConfig& cfg = SensorHealthConfig()) : cfg_(cfg) {}

    // Result of an initialisation attempt (at boot or a retry).
    void onInit(bool ok, uint32_t nowMs);
    // Result of a read: ok = no bus error, items = data received.
    Event onRead(bool ok, int items, uint32_t nowMs);
    bool retryDue(uint32_t nowMs) const;
    // Before a retry: release the bus first? Not for a sensor that went silent
    // while the bus worked - unless a retry has failed since, as a stuck bus
    // then explains it.
    bool busResetAdvised() const { return lastLoss_ != Loss::NoData || failedInits_ > 0; }

    bool ok() const { return ok_; }
    Loss lastLoss() const { return lastLoss_; }
    uint32_t errors() const { return errors_; }          // bus errors, total
    uint32_t losses() const { return losses_; }          // working -> lost
    uint32_t recoveries() const { return recoveries_; }  // lost -> working again

private:
    Event lose(Loss why);

    SensorHealthConfig cfg_;
    bool ok_ = false;
    bool tried_ = false;      // an initialisation was attempted since the loss
    bool everOk_ = false;
    uint32_t attemptMs_ = 0;
    uint32_t lastDataMs_ = 0;
    uint32_t runErrors_ = 0;  // consecutive
    uint32_t failedInits_ = 0;  // since the last loss or success
    uint32_t errors_ = 0;
    uint32_t losses_ = 0;
    uint32_t recoveries_ = 0;
    Loss lastLoss_ = Loss::None;
};

}  // namespace core
