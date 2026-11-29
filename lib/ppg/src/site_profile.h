// Measurement-site profiles. The heart-rate chain is the same everywhere; SpO2
// is reported only at the fingertip.
//
// Why no wrist SpO2 (dorsal wrist, MAX30102 red/IR, 2026-10 captures): with
// the reference oximeter at 98-100 % the fingertip gave R = 0.42-0.46 in every
// session, while the wrist gave R = 0.5 to 1.85 depending on strap pressure
// (a tight strap squeezes the shallow vessels the red light reaches, and the
// red pulse sinks below the noise). That spread is as large as the change a
// fall from 98 % to ~88 % causes, so a calibrated wrist value could read
// normal for a hypoxic wearer. Wrist SpO2 needs different optics (more
// LED/photodiode pairs, larger spacing) and a multi-subject calibration.
#pragma once

#include <cstdint>

#include "ppg_pipeline.h"

namespace ppg {

enum class Site : uint8_t { Wrist = 0, Finger = 1 };

PpgConfig siteConfig(Site site, float fs);

const char* siteName(Site site);
bool parseSite(const char* text, Site& site);  // "wrist" / "finger", any case

}  // namespace ppg
