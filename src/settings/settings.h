// User settings kept in NVS. Reads are lock-free (atomics), so the PPG task
// can poll them every cycle. Changes take effect at once but are written to
// flash later by persistPending(), so a burst of changes (e.g. BLE writes)
// costs one flash write and never runs on the caller's task.
#pragma once

#include <cstdint>

#include "site_profile.h"

namespace settings {

void begin();  // loads from NVS, defaults to the wrist (it is a watch)

ppg::Site site();
void setSite(ppg::Site site);  // from console, BLE or the button
void toggleSite();

void persistPending(uint32_t nowMs);  // call periodically from one task (UI)

}  // namespace settings
