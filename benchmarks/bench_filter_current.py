"""
Current-draw & jitter A/B hardware benchmark (unfiltered vs One Euro + slew).

Streams two identical 20-second hand-pose profiles (with realistic webcam-like
landmark noise) to the ESP32 over serial:
  Phase A: RAW unfiltered commands (no One Euro, no slew limiting)
  Phase B: FILTERED commands (One Euro filter + ArmCommander slew limiter)

If an INA219 is wired (current_mA >= 0 in ESP32 STAT lines), logs real mean
and peak current and calculates the measured percentage change. Otherwise,
prompts for your bench PSU / USB meter average reading for Phase A and Phase B.
"""

import argparse
import json
import os
import sys
import time
from datetime import datetime, timezone

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VISION_DIR = os.path.join(REPO_ROOT, "vision")
LOG_DIR = os.path.join(REPO_ROOT, "logs")
sys.path.insert(0, VISION_DIR)

from hand_tracker import ArmCommander, OneEuroFilter  # noqa: E402


def encode_cmd(angles) -> bytes:
    vals = [int(np.clip(round(a), 0, 180)) for a in angles]
    checksum = sum(vals) & 0xFF
    return bytes([0xAA] + vals + [checksum])


def run_phase(ser, filtered: bool, duration_s: float = 20.0, hz: float = 50.0, seed: int = 42):
    rng = np.random.default_rng(seed)
    filters = [OneEuroFilter() for _ in range(5)]
    commander = ArmCommander(n_joints=5, max_deg_per_sec=180.0)

    dt = 1.0 / hz
    steps = int(duration_s * hz)
    currents = []
    brownouts_seen = 0
    cmd_diffs = []
    prev_sent = None

    t0 = time.perf_counter()
    for i in range(steps):
        t_sim = i * dt
        # Slow sinusoidal trajectory + MediaPipe-like +/- 2.5 deg optical jitter
        base = [
            90.0 + 30.0 * np.sin(0.8 * t_sim),
            90.0 + 25.0 * np.cos(0.6 * t_sim),
            90.0 + 35.0 * np.sin(0.5 * t_sim),
            90.0 + 20.0 * np.sin(0.9 * t_sim),
            90.0 + 40.0 * (0.5 + 0.5 * np.sin(0.4 * t_sim)),
        ]
        noisy = [b + float(rng.normal(0.0, 2.5)) for b in base]

        if filtered:
            t_now = time.time()
            smoothed = [f(v, t_now) for f, v in zip(filters, noisy)]
            sent = list(commander.update(smoothed))
        else:
            sent = noisy

        if prev_sent is not None:
            cmd_diffs.append(float(np.mean(np.abs(np.array(sent) - np.array(prev_sent)))))
        prev_sent = sent

        if ser is not None:
            ser.write(encode_cmd(sent))
            while ser.in_waiting:
                line = ser.readline().decode(errors="ignore").strip()
                if line.startswith("STAT "):
                    for tok in line.split():
                        if tok.startswith("current_mA="):
                            val = float(tok.split("=", 1)[1])
                            if val >= 0:
                                currents.append(val)
                        elif tok.startswith("brownouts="):
                            brownouts_seen = max(brownouts_seen, int(tok.split("=", 1)[1]))

        target_t = t0 + (i + 1) * dt
        sleep_s = target_t - time.perf_counter()
        if sleep_s > 0:
            time.sleep(sleep_s)

    return {
        "mean_step_deg": round(float(np.mean(cmd_diffs)), 3) if cmd_diffs else 0.0,
        "ina219_samples": len(currents),
        "mean_current_mA": round(float(np.mean(currents)), 2) if currents else None,
        "peak_current_mA": round(float(np.max(currents)), 2) if currents else None,
        "brownouts_reported": brownouts_seen,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--serial", required=True, help="ESP32 COM port (e.g., COM5)")
    ap.add_argument("--duration", type=float, default=20.0)
    args = ap.parse_args()

    import serial
    os.makedirs(LOG_DIR, exist_ok=True)
    ser = serial.Serial(args.serial, 115200, timeout=0.05)
    time.sleep(2.0)
    ser.reset_input_buffer()

    print(f"Phase A (RAW unfiltered, {args.duration}s)...")
    raw_res = run_phase(ser, filtered=False, duration_s=args.duration)
    if raw_res["mean_current_mA"] is None:
        raw_res["manual_current_mA"] = float(input("Enter bench PSU / meter average mA for Phase A (RAW): "))

    time.sleep(2.0)
    print(f"Phase B (One Euro + Slew Limited, {args.duration}s)...")
    flt_res = run_phase(ser, filtered=True, duration_s=args.duration)
    if flt_res["mean_current_mA"] is None:
        flt_res["manual_current_mA"] = float(input("Enter bench PSU / meter average mA for Phase B (FILTERED): "))

    ser.close()

    i_raw = raw_res["mean_current_mA"] or raw_res.get("manual_current_mA")
    i_flt = flt_res["mean_current_mA"] or flt_res.get("manual_current_mA")
    reduction_pct = ((i_raw - i_flt) / i_raw) * 100.0 if i_raw and i_raw > 0 else None

    out = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "phase_a_raw": raw_res,
        "phase_b_filtered": flt_res,
        "current_reduction_pct": round(reduction_pct, 2) if reduction_pct is not None else None,
    }
    out_path = os.path.join(LOG_DIR, "current_ab_benchmark.json")
    with open(out_path, "w") as f:
        json.dump(out, f, indent=2)
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
