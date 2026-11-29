#!/usr/bin/env python3
"""Offline analysis of a capture made with tools/capture.py.

Independent reference: zero-phase Butterworth bandpass + Welch spectrum over
sliding 8 s windows (spectral peak = heart rate, peak power share = quality).
Compares it with the firmware's own 1 Hz estimates and saves a plot.

  python3 tools/analyze.py data/wrist_rest [--ref-bpm 72]
"""
import argparse
import sys

import numpy as np
from scipy import signal

FS_NOMINAL = 50.0
WIN_SEC = 8.0
STEP_SEC = 1.0
BAND = (0.5, 4.0)
HR_RANGE = (40.0, 200.0)


def load(prefix):
    raw = np.genfromtxt(prefix + "_raw.csv", delimiter=",", names=True)
    try:
        est = np.genfromtxt(prefix + "_est.csv", delimiter=",", names=True)
        est = est if est.size > 1 else None
    except (OSError, ValueError):
        est = None
    return raw, est


def measured_fs(raw):
    # Samples arrive in batches; regress sample index on host-side ms.
    ms, idx = raw["ms"], raw["idx"]
    if len(ms) < 100 or ms[-1] <= ms[0]:
        return FS_NOMINAL
    slope = np.polyfit(ms, idx, 1)[0]
    return float(slope * 1000.0)


def spectral_hr(x, fs):
    nper = min(len(x), int(fs * WIN_SEC))
    f, p = signal.welch(x, fs=fs, nperseg=nper, nfft=4096, detrend="linear")
    lo, hi = HR_RANGE[0] / 60.0, HR_RANGE[1] / 60.0
    m = (f >= lo) & (f <= hi)
    k = np.argmax(p[m])
    peak_f = f[m][k]
    near = m & (np.abs(f - peak_f) <= 0.15)
    share = p[near].sum() / p[(f >= BAND[0]) & (f <= BAND[1])].sum()
    return peak_f * 60.0, share


def sliding(raw, fs):
    sos = signal.butter(2, BAND, btype="bandpass", fs=FS_NOMINAL, output="sos")
    ir = signal.sosfiltfilt(sos, raw["ir"] - raw["ir"].mean())
    red = signal.sosfiltfilt(sos, raw["red"] - raw["red"].mean())
    win, step = int(WIN_SEC * FS_NOMINAL), int(STEP_SEC * FS_NOMINAL)
    rows = []
    led = raw["led_ir"] * 1000 + raw["led_red"]
    for s in range(0, len(ir) - win + 1, step):
        e = s + win
        if np.ptp(led[s:e]) != 0:  # LED changed inside window
            continue
        hr, share = spectral_hr(ir[s:e], fs)
        dc_ir, dc_red = raw["ir"][s:e].mean(), raw["red"][s:e].mean()
        rms_ir, rms_red = ir[s:e].std(), red[s:e].std()
        r = (rms_red / dc_red) / (rms_ir / dc_ir)
        corr = np.corrcoef(ir[s:e], red[s:e])[0, 1]
        pi = 100 * 2.828 * rms_ir / dc_ir
        rows.append((raw["idx"][e - 1] / fs, hr, share, r, corr, pi, raw["motion_mg"][s:e].max()))
    return np.array(rows), ir, red


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prefix")
    ap.add_argument("--ref-bpm", type=float, default=None, help="reference heart rate for error stats")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    raw, est = load(args.prefix)
    fs = measured_fs(raw)
    print(f"{len(raw)} samples, {len(raw) / fs:.1f} s, measured fs={fs:.3f} Hz")
    print(f"IR  DC {raw['ir'].min():.0f}..{raw['ir'].max():.0f}   Red DC {raw['red'].min():.0f}..{raw['red'].max():.0f}"
          f"   LED ir={sorted(set(raw['led_ir'].astype(int)))} red={sorted(set(raw['led_red'].astype(int)))}")

    rows, ir, red = sliding(raw, fs)
    if len(rows):
        print("\n  t[s]  specHR  share   R     corr   PI%   motion_mg")
        for t, hr, sh, r, c, pi, mo in rows[:: max(1, len(rows) // 25)]:
            print(f"{t:6.1f}  {hr:6.1f}  {sh:5.2f}  {r:5.2f}  {c:5.2f}  {pi:5.2f}  {mo:5.0f}")
        good = rows[rows[:, 2] > 0.5]
        if len(good):
            print(f"\nreference spectral HR (share>0.5, {len(good)}/{len(rows)} windows): "
                  f"median {np.median(good[:, 1]):.1f} BPM, IQR {np.percentile(good[:, 1], 25):.1f}-"
                  f"{np.percentile(good[:, 1], 75):.1f}")

    if est is not None:
        on = est[(est["contact"] == 1) & (est["bpm"] > 0)]
        print(f"\nfirmware: {len(on)}/{len(est)} estimates with HR")
        if len(on):
            print(f"  firmware HR median {np.median(on['bpm']):.1f}, min {on['bpm'].min():.1f}, max {on['bpm'].max():.1f}"
                  f", mean SQI {on['sqi'].mean():.2f}, SpO2 median {np.median(on['spo2'][on['spo2'] > 0]) if (on['spo2'] > 0).any() else 0:.1f}")
            if args.ref_bpm:
                err = on["bpm"] - args.ref_bpm
                print(f"  vs reference {args.ref_bpm:.1f}: mean err {err.mean():+.2f}, MAE {np.abs(err).mean():.2f}, "
                      f"within 5 BPM {100 * np.mean(np.abs(err) <= 5):.0f}%")

    if args.no_plot:
        return 0
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = raw["idx"] / fs
    fig, ax = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
    ax[0].plot(t, raw["ir"], lw=0.6, label="IR raw")
    ax[0].plot(t, raw["red"], lw=0.6, label="Red raw")
    ax[0].legend(loc="upper right")
    ax[0].set_ylabel("counts")
    ax[1].plot(t, -ir, lw=0.7, label="IR bandpassed (inverted)")
    ax[1].plot(t, -red * (ir.std() / max(red.std(), 1e-9)), lw=0.5, alpha=0.7, label="Red (scaled)")
    ax[1].legend(loc="upper right")
    f, tt, sxx = signal.spectrogram(ir, fs=fs, nperseg=int(fs * WIN_SEC), noverlap=int(fs * (WIN_SEC - 1)), nfft=2048)
    m = (f >= 0.5) & (f <= 3.5)
    ax[2].pcolormesh(tt + t[0], f[m] * 60, 10 * np.log10(sxx[m] + 1e-9), shading="auto")
    if est is not None:
        e = est[est["bpm"] > 0]
        ax[2].plot(e["ms"] / 1000.0 - (raw["ms"][0] / 1000.0 - t[0]), e["bpm"], "w.-", lw=1, label="firmware HR")
        ax[2].legend(loc="upper right")
    if args.ref_bpm:
        ax[2].axhline(args.ref_bpm, color="r", ls="--")
    ax[2].set_ylabel("BPM")
    if len(rows):
        ax[3].plot(rows[:, 0], rows[:, 2], label="spectral share")
        ax[3].plot(rows[:, 0], np.clip(rows[:, 4], 0, 1), label="red/IR corr")
    if est is not None:
        ax[3].plot(est["ms"] / 1000.0 - (raw["ms"][0] / 1000.0 - t[0]), est["sqi"], label="firmware SQI")
    ax[3].legend(loc="upper right")
    ax[3].set_xlabel("time [s]")
    fig.tight_layout()
    out = args.prefix + ".png"
    fig.savefig(out, dpi=90)
    print(f"plot -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
