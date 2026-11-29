#!/usr/bin/env python3
"""Record PPG data from the smartwatch over USB serial, or over BLE through the
ble-serial port (--port /tmp/ttyBLE, see README "Nạp code và debug không dây").

Switches the firmware console to "raw" mode and writes:
  <out>_raw.csv  every sample:  idx,ms,ir,red,led_ir,led_red,motion_mg,gyro_dps,accel_ref_mg
  <out>_est.csv  1 Hz estimates: ms,contact,bpm,bpm_ac,sqi,...,host_time (unix s)
Estimates are echoed live so you can watch the measurement.

  python3 tools/capture.py --seconds 120 --out data/wrist_rest [--site wrist|finger]

Guided protocol: --phases "still:60,turn:20,still:30" prints what to do in each
phase (with a countdown) and logs the phase start times to <out>_phases.csv;
--seconds is then the total of the phases.
"""
import argparse
import os
import sys
import time

import serial

EST_FIELDS = ("ms,contact,bpm,bpm_ac,sqi,bpm_beats,accepted,motion,spo2,ratio,corr,pi,"
              "dc_ir,dc_red,led_ir,led_red,fs,ovf,channel,slope,est_us,site,motion_now,drift,spo2_fresh")
RAW_FIELDS = "idx,ms,ir,red,led_ir,led_red,motion_mg,gyro_dps,accel_ref_mg"
MOTION = {"0": "still", "1": "light", "2": "MOVE"}
PHASE_TEXT = {
    "still": "GIỮ YÊN: đặt tay lên bàn, thả lỏng các ngón",
    "turn": "XOAY CỔ TAY qua lại chậm (lật ngửa / úp bàn tay)",
    "tap": "CỬ ĐỘNG NGÓN TAY như gõ phím, cổ tay vẫn đặt yên",
    "swing": "VUNG TAY như đang đi bộ",
    "press": "ẤN MẠNH rồi NHẸ ngón tay lên cảm biến, xen kẽ",
    "wiggle": "NGỌ NGUẬY ngón tay trên cảm biến (không nhấc ra)",
}


def open_port(port: str) -> serial.Serial:
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = 0.2
    s.dtr = False  # do not reset the board when opening
    s.rts = False
    s.open()
    return s


def start_streaming(port: serial.Serial, site) -> None:
    if site:
        port.write(f"site {site}\n".encode())
        time.sleep(0.2)
    port.write(b"raw\n")


def reopen(path: str, site, deadline: float):
    """The USB link drops when the cable is tugged: wait for the port to come back."""
    print("  !! USB lost, waiting for the port...")
    while time.time() < deadline:
        try:
            port = open_port(path)
            time.sleep(0.3)
            start_streaming(port, site)  # the board may have rebooted (power loss)
            print("  !! USB back")
            return port
        except (serial.SerialException, OSError):
            time.sleep(0.5)
    return None


def parse_phases(text: str) -> list:
    phases = []
    for item in text.split(","):
        name, _, sec = item.partition(":")
        if name not in PHASE_TEXT or not sec:
            raise SystemExit(f"bad phase '{item}' (names: {', '.join(PHASE_TEXT)})")
        phases.append((name, float(sec)))
    return phases


class Guide:
    """Announces the protocol phases and records when each one started."""

    def __init__(self, phases: list, out: str):
        self.phases = phases
        self.log = open(out + "_phases.csv", "w")
        self.log.write("phase,name,start_host_time\n")
        self.index = -1
        self.t0 = time.time()

    def tick(self) -> str:
        """Returns a short status prefix; prints a banner when a phase starts."""
        elapsed = time.time() - self.t0
        start = 0.0
        for i, (name, sec) in enumerate(self.phases):
            if elapsed < start + sec:
                if i != self.index:
                    self.index = i
                    self.log.write(f"{i},{name},{time.time():.2f}\n")
                    self.log.flush()
                    print(f"\n{'=' * 12} [{i + 1}/{len(self.phases)}] {PHASE_TEXT[name]} — {sec:.0f} s {'=' * 12}\n")
                return f"[{name} {start + sec - elapsed:4.0f}s]"
            start += sec
        return "[end]"

    def close(self) -> None:
        self.log.close()


def show_estimate(fields: list, prefix: str = "") -> None:
    v = dict(zip(EST_FIELDS.split(","), fields))
    if v["contact"] != "1":
        print(f"{prefix}  t={int(v['ms']) / 1000:7.1f}s  no contact  dcIR={v['dc_ir']}")
        return
    print(f"{prefix}  t={int(v['ms']) / 1000:7.1f}s  HR={float(v['bpm']):5.1f}  ac={float(v['bpm_ac']):5.1f}"
          f"  sqi={float(v['sqi']):.2f}  acc={v['accepted']}"
          f"  mot={MOTION.get(v.get('motion_now'), '?'):5s}/{MOTION.get(v['motion'], '?'):5s}"
          f"  SpO2={float(v['spo2']):4.1f}{'*' if v.get('spo2_fresh') == '1' else ' '} R={float(v['ratio']):.2f}"
          f"  corr={float(v['corr']):.2f}  PI={float(v['pi']):.2f}%  drift={v.get('drift', '?')}%"
          f"  LED={v['led_ir']}/{v['led_red']}  ch={'IR' if v.get('channel') == '0' else 'IR-R'}"
          f"  {v.get('est_us', '?')}us  {'finger' if v.get('site') == '1' else 'wrist'}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--seconds", type=float, default=120.0)
    ap.add_argument("--out", default="data/capture")
    ap.add_argument("--site", choices=("wrist", "finger"), help="switch the SpO2 calibration first")
    ap.add_argument("--phases", help='guided protocol, e.g. "still:60,turn:20,still:30"')
    args = ap.parse_args()
    phases = parse_phases(args.phases) if args.phases else []
    if phases:
        args.seconds = sum(sec for _, sec in phases)

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    port = open_port(args.port)
    time.sleep(0.3)
    port.reset_input_buffer()
    start_streaming(port, args.site)

    if phases:
        for k in range(5, 0, -1):
            print(f"Bắt đầu sau {k} s... (làm theo hướng dẫn hiện ra)")
            time.sleep(1.0)
        port.reset_input_buffer()
    guide = Guide(phases, args.out) if phases else None

    raw_n = est_n = 0
    with open(args.out + "_raw.csv", "w") as raw, open(args.out + "_est.csv", "w") as est:
        raw.write(RAW_FIELDS + "\n")
        est.write(EST_FIELDS + ",host_time\n")
        end = time.time() + args.seconds
        while time.time() < end:
            prefix = guide.tick() if guide else ""
            try:
                line = port.readline().decode("ascii", errors="replace").strip()
            except (serial.SerialException, OSError):
                port.close()
                port = reopen(args.port, args.site, end)
                if port is None:
                    break
                continue
            if not line:
                continue
            if line.startswith("R,"):
                raw.write(line[2:] + "\n")
                raw_n += 1
            elif line.startswith("H,"):
                est.write(f"{line[2:]},{time.time():.2f}\n")
                est_n += 1
                show_estimate(line[2:].split(","), prefix)
            elif not line.startswith("#"):
                print("  |", line)
    if guide:
        guide.close()
        print("\n===== XONG — có thể thả lỏng =====\n")
    if port is not None:
        try:
            port.write(b"stats\n")
            port.close()
        except (serial.SerialException, OSError):
            pass
    print(f"saved {raw_n} samples -> {args.out}_raw.csv, {est_n} estimates -> {args.out}_est.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
