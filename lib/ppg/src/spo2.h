// SpO2 by the ratio-of-ratios method, robust to common-mode interference.
//
// Model of the bandpassed channels (counts):
//   ir  = DCir  * a(t)     + n(t)      a: arterial pulse
//   red = DCred * R * a(t) + n(t)      n: ambient-light leak / pickup, which
//                                         adds the SAME counts to both channels
// The difference u = ir - red holds no n(t), so covariances against it give
//   Cov(red,u) / Cov(ir,u) = DCred*R / DCir   ->   R
// whereas the classic RMS ratio is pulled towards DCir/DCred by n(t).
//   SpO2 = -45.060 R^2 + 30.354 R + 94.845   (Maxim MAX3010x calibration)
//
// That curve is a fingertip calibration; see site_profile.h for why the wrist
// does not get one.
#pragma once

#include <cmath>
#include <cstddef>

namespace ppg {

struct Spo2Result {
    bool valid = false;
    float spo2 = 0.0f;
    float ratio = 0.0f;
    float corr = 0.0f;            // Pearson correlation red vs IR
    float redIrSlope = 0.0f;      // Cov(red,ir)/Var(ir): ~1 when common-mode dominates
    float perfusionIndex = 0.0f;  // arterial pulse p-p / DC, in percent
};

// Valid range of the fingertip calibration (SpO2 ~74-100 %). Outside it the
// result is reported as unknown rather than clamped.
constexpr float kSpo2RatioMin = 0.2f;
constexpr float kSpo2RatioMax = 1.1f;
constexpr float kSpo2Floor = 70.0f;
constexpr float kSpo2Ceil = 100.0f;

inline float spo2FromRatio(float r) {
    const float s = -45.060f * r * r + 30.354f * r + 94.845f;
    return std::fmin(kSpo2Ceil, std::fmax(kSpo2Floor, s));
}

template <typename Seq>
Spo2Result computeSpo2(const Seq& ir, const Seq& red, size_t n, float dcIr, float dcRed,
                       float minCorr) {
    Spo2Result res;
    if (n < 2 || dcIr <= 0.0f || dcRed <= 0.0f) return res;

    double mi = 0.0, mr = 0.0;
    for (size_t i = 0; i < n; ++i) {
        mi += ir[i];
        mr += red[i];
    }
    mi /= static_cast<double>(n);
    mr /= static_cast<double>(n);

    double sii = 0.0, srr = 0.0, sir = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double a = ir[i] - mi;
        const double b = red[i] - mr;
        sii += a * a;
        srr += b * b;
        sir += a * b;
    }
    if (sii <= 0.0 || srr <= 0.0) return res;

    res.corr = static_cast<float>(sir / std::sqrt(sii * srr));
    res.redIrSlope = static_cast<float>(sir / sii);

    const double covIrU = sii - sir;   // Cov(ir, ir - red)
    const double covRedU = sir - srr;  // Cov(red, ir - red)
    const double varU = sii - 2.0 * sir + srr;
    if (covIrU <= 0.0 || varU <= 0.0) return res;

    res.ratio = static_cast<float>((dcIr / dcRed) * covRedU / covIrU);
    // Pulse share of IR is DCir*a with DCir - R*DCred = DCir*varU/covIrU,
    // so rms(a) = rms(u) * covIrU / (DCir * varU). p-p ~ 2*sqrt(2) * rms.
    const double rmsA = std::sqrt(varU / n) * covIrU / (dcIr * varU);
    res.perfusionIndex = static_cast<float>(100.0 * 2.828427 * rmsA);
    res.spo2 = spo2FromRatio(res.ratio);
    res.valid = res.corr >= minCorr && res.ratio >= kSpo2RatioMin && res.ratio <= kSpo2RatioMax;
    return res;
}

}  // namespace ppg
