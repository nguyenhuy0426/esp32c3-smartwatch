// BLE connections that are not secured yet - not paired, or a paired device
// that has not started encryption - each with the time it was first seen so.
// One that stays so for too long is to be dropped: it holds a connection slot
// without being allowed to do anything.
#pragma once

#include <cstddef>
#include <cstdint>

namespace core {

class UnsecuredLinks {
 public:
    static constexpr size_t kCapacity = 4;  // >= the BLE controller's connection limit

    struct Overdue {
        uint16_t link;
        bool first;  // not reported before
    };

    // links: the connections unsecured now (others are forgotten; beyond
    // kCapacity ignored). Writes those unsecured for timeoutMs or longer to
    // out (room for kCapacity) and returns their count.
    size_t update(const uint16_t* links, size_t count, uint32_t nowMs, uint32_t timeoutMs, Overdue* out);
    // The link dropped: a new connection may get its handle.
    void forget(uint16_t link);

 private:
    struct Entry {
        uint16_t link;
        uint32_t sinceMs;
        bool reported;
    };

    Entry entries_[kCapacity] = {};
    size_t count_ = 0;
};

}  // namespace core
