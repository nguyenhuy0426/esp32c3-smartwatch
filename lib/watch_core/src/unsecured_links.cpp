#include "unsecured_links.h"

namespace core {

size_t UnsecuredLinks::update(const uint16_t* links, size_t count, uint32_t nowMs, uint32_t timeoutMs,
                              Overdue* out) {
    Entry next[kCapacity];
    size_t kept = 0;
    for (size_t i = 0; i < count && kept < kCapacity; ++i) {
        Entry e{links[i], nowMs, false};
        for (size_t j = 0; j < count_; ++j) {
            if (entries_[j].link == links[i]) e = entries_[j];
        }
        next[kept++] = e;
    }
    size_t overdue = 0;
    for (size_t i = 0; i < kept; ++i) {
        if (nowMs - next[i].sinceMs < timeoutMs) continue;
        out[overdue++] = Overdue{next[i].link, !next[i].reported};
        next[i].reported = true;
    }
    for (size_t i = 0; i < kept; ++i) entries_[i] = next[i];
    count_ = kept;
    return overdue;
}

void UnsecuredLinks::forget(uint16_t link) {
    size_t kept = 0;
    for (size_t i = 0; i < count_; ++i) {
        if (entries_[i].link != link) entries_[kept++] = entries_[i];
    }
    count_ = kept;
}

}  // namespace core
