#include "site_profile.h"

#include <cctype>

namespace ppg {

namespace {

bool equalsIgnoreCase(const char* a, const char* b) {
    for (; *a && *b; ++a, ++b) {
        if (std::tolower(static_cast<unsigned char>(*a)) != std::tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
    }
    return *a == *b;
}

}  // namespace

PpgConfig siteConfig(Site site, float fs) {
    PpgConfig c;
    c.fs = fs;
    c.spo2Enabled = site == Site::Finger;
    // At the fingertip red and IR pulses are near copies (corr >= 0.95 in
    // every still capture); a lower correlation means noise or movement.
    if (site == Site::Finger) c.spo2MinCorr = 0.90f;
    return c;
}

const char* siteName(Site site) { return site == Site::Wrist ? "wrist" : "finger"; }

bool parseSite(const char* text, Site& site) {
    if (!text) return false;
    if (equalsIgnoreCase(text, "wrist")) {
        site = Site::Wrist;
        return true;
    }
    if (equalsIgnoreCase(text, "finger")) {
        site = Site::Finger;
        return true;
    }
    return false;
}

}  // namespace ppg
