// Replays a raw capture (tools/capture.py) through the firmware's own PPG
// pipeline on the PC, so algorithm changes can be evaluated on real data.
//
//   tools/replay/build.sh
//   .pio/replay data/wrist_rest1 [--site wrist|finger] [--fs 49.8] [--ref 72] [--quiet] [key=value ...]
//
// Tunables (key=value): hp lp window minwin sqi_lock sqi_accept sqi_motion
//                       jump alpha hold bpmmin bpmmax edge_pen clean
//                       light_g light_dps active_g active_dps (motion levels)
//                       spo2_corr spo2_pi spo2_drift
// Captures from before v2.2 have no gyro column: motion is accel-only there.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "ppg_pipeline.h"
#include "site_profile.h"

namespace {

struct Row {
    uint32_t idx, ms;
    ppg::PpgSample s;
};

bool loadRaw(const std::string& path, std::vector<Row>& rows) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    std::getline(in, line);  // header
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string f[9];
        for (auto& v : f) std::getline(ss, v, ',');
        if (f[6].empty()) continue;
        Row r{};
        r.idx = static_cast<uint32_t>(std::stoul(f[0]));
        r.ms = static_cast<uint32_t>(std::stoul(f[1]));
        r.s.ir = static_cast<uint32_t>(std::stoul(f[2]));
        r.s.red = static_cast<uint32_t>(std::stoul(f[3]));
        r.s.ledIr = static_cast<uint8_t>(std::stoi(f[4]));
        r.s.ledRed = static_cast<uint8_t>(std::stoi(f[5]));
        r.s.motionG = std::stof(f[6]) / 1000.0f;
        if (!f[7].empty()) r.s.rotationDps = std::stof(f[7]);
        if (!f[8].empty()) r.s.accelRef = std::stof(f[8]) / 1000.0f;
        rows.push_back(r);
    }
    return true;
}

bool applyOverride(ppg::PpgConfig& c, const char* kv) {
    const char* eq = std::strchr(kv, '=');
    if (!eq) return false;
    const std::string k(kv, eq - kv);
    const float v = std::strtof(eq + 1, nullptr);
    if (k == "hp") c.highpassHz = v;
    else if (k == "lp") c.lowpassHz = v;
    else if (k == "window") c.windowSec = v;
    else if (k == "minwin") c.minWindowSec = v;
    else if (k == "sqi_lock") c.tracker.sqiLock = v;
    else if (k == "sqi_accept") c.tracker.sqiAccept = v;
    else if (k == "sqi_motion") c.tracker.sqiMotion = v;
    else if (k == "jump") c.tracker.maxJumpBpm = v;
    else if (k == "alpha") c.tracker.alpha = v;
    else if (k == "hold") c.tracker.holdSec = v;
    else if (k == "light_g") c.motion.lightG = v;
    else if (k == "light_dps") c.motion.lightDps = v;
    else if (k == "active_g") c.motion.activeG = v;
    else if (k == "active_dps") c.motion.activeDps = v;
    else if (k == "spo2_corr") c.spo2MinCorr = v;
    else if (k == "spo2_pi") c.spo2MinPi = v;
    else if (k == "spo2_drift") c.spo2MaxDcDriftPct = v;
    else if (k == "bpmmin") c.bpmMin = v;
    else if (k == "edge_pen") c.lowRateSqiPenalty = v;
    else if (k == "clean") c.cleanSlopeMax = v;
    else if (k == "bpmmax") c.bpmMax = v;
    else return false;
    return true;
}

// Sensor rate from the sample index vs. firmware millis (batch timestamps).
float estimateFs(const std::vector<Row>& rows) {
    if (rows.size() < 500) return 50.0f;
    const Row& a = rows[rows.size() / 10];
    const Row& b = rows.back();
    return 1000.0f * static_cast<float>(b.idx - a.idx) / static_cast<float>(b.ms - a.ms);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <capture-prefix> [--site wrist|finger] [--fs HZ] [--ref BPM] [--quiet] [key=value...]\n", argv[0]);
        return 2;
    }
    // The site profile is the base that key=value overrides tune, wherever --site appears.
    ppg::Site site = ppg::Site::Wrist;
    for (int i = 2; i + 1 < argc; ++i) {
        if (!std::strcmp(argv[i], "--site") && !ppg::parseSite(argv[i + 1], site)) {
            std::fprintf(stderr, "unknown site '%s' (wrist|finger)\n", argv[i + 1]);
            return 2;
        }
    }
    ppg::PpgConfig cfg = ppg::siteConfig(site, 50.0f);
    float fs = 0.0f, ref = 0.0f;
    bool quiet = false;
    for (int i = 2; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--site") && i + 1 < argc) ++i;  // handled above
        else if (!std::strcmp(argv[i], "--fs") && i + 1 < argc) fs = std::strtof(argv[++i], nullptr);
        else if (!std::strcmp(argv[i], "--ref") && i + 1 < argc) ref = std::strtof(argv[++i], nullptr);
        else if (!std::strcmp(argv[i], "--quiet")) quiet = true;
        else if (!applyOverride(cfg, argv[i])) {
            std::fprintf(stderr, "unknown option '%s'\n", argv[i]);
            return 2;
        }
    }

    std::vector<Row> rows;
    if (!loadRaw(std::string(argv[1]) + "_raw.csv", rows) || rows.empty()) {
        std::fprintf(stderr, "cannot read %s_raw.csv\n", argv[1]);
        return 1;
    }
    if (fs <= 0.0f) fs = estimateFs(rows);

    ppg::PpgPipeline pipe(cfg);
    pipe.setActualSampleRate(fs);
    if (!quiet) {
        std::printf("t_s,contact,bpm,bpm_ac,sqi,bpm_beats,accepted,motion,spo2,ratio,corr,pi,motion_now,drift,"
                    "spo2_fresh\n");
    }

    int cycles = 0, withHr = 0, accepted = 0, within5 = 0, fresh = 0;
    int levelCycles[3] = {0, 0, 0};
    double absErr = 0.0, sumHr = 0.0;
    std::vector<float> hrs;
    for (const Row& r : rows) {
        const ppg::PpgOutput& o = pipe.push(r.s);
        if (!o.updated) continue;
        ++cycles;
        accepted += o.accepted;
        fresh += o.spo2Fresh;
        ++levelCycles[static_cast<int>(o.motionNow)];
        if (o.bpm > 0.0f) {
            ++withHr;
            sumHr += o.bpm;
            hrs.push_back(o.bpm);
            if (ref > 0.0f) {
                absErr += std::fabs(o.bpm - ref);
                within5 += std::fabs(o.bpm - ref) <= 5.0f;
            }
        }
        if (!quiet) {
            std::printf("%.1f,%d,%.1f,%.1f,%.2f,%.1f,%d,%d,%.1f,%.3f,%.2f,%.3f,%d,%.1f,%d\n", r.idx / fs, o.contact,
                        o.bpm, o.bpmAutocorr, o.sqi, o.bpmBeats, o.accepted, static_cast<int>(o.motion), o.spo2,
                        o.ratioR, o.corrRedIr, o.perfusionIndex, static_cast<int>(o.motionNow), o.dcDriftPct,
                        o.spo2Fresh);
        }
    }
    std::fprintf(stderr, "fs=%.3f  cycles=%d  with_hr=%d (%.0f%%)  accepted=%d  mean_hr=%.1f", fs, cycles, withHr,
                 cycles ? 100.0 * withHr / cycles : 0.0, accepted, withHr ? sumHr / withHr : 0.0);
    if (ref > 0.0f && withHr) {
        std::fprintf(stderr, "  MAE=%.2f  within5=%.0f%%", absErr / withHr, 100.0 * within5 / withHr);
    }
    std::fprintf(stderr, "  still/light/moving=%d/%d/%d  spo2_fresh=%d\n", levelCycles[0], levelCycles[1],
                 levelCycles[2], fresh);
    return 0;
}
