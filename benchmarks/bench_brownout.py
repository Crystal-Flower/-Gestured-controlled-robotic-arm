"""
ESP32 brownout stress test.

Drives all 5 servos through high-duty dynamic sweeps for N cycles while
monitoring ESP32 serial output for BOOT events and ESP_RST_BROWNOUT counters.
"""

import argparse
import json
import os
import time
from datetime import datetime, timezone

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(REPO_ROOT, "logs")


def encode_cmd(angles) -> bytes:
    vals = [int(np.clip(round(a), 0, 180)) for a in angles]
    return bytes([0xAA] + vals + [sum(vals) & 0xFF])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--serial", required=True, help="ESP32 COM port (e.g., COM5)")
    ap.add_argument("--cycles", type=int, default=100)
    args = ap.parse_args()

    import serial
    os.makedirs(LOG_DIR, exist_ok=True)
    ser = serial.Serial(args.serial, 115200, timeout=0.05)
    time.sleep(2.0)

    initial_boot = None
    boot_events = []
    brownout_counts = []

    waypoints = [
        [45, 60, 120, 45, 20],
        [135, 120, 60, 135, 160],
        [90, 90, 90, 90, 90],
    ]

    for c in range(1, args.cycles + 1):
        for wp in waypoints:
            ser.write(encode_cmd(wp))
            time.sleep(0.25)
            while ser.in_waiting:
                line = ser.readline().decode(errors="ignore").strip()
                if line.startswith("BOOT "):
                    if initial_boot is None:
                        initial_boot = line
                    else:
                        boot_events.append({"cycle": c, "line": line})
                elif line.startswith("STAT "):
                    for tok in line.split():
                        if tok.startswith("brownouts="):
                            brownout_counts.append(int(tok.split("=", 1)[1]))

    ser.close()
    delta_brownouts = (
        (max(brownout_counts) - min(brownout_counts))
        if brownout_counts else len(boot_events)
    )

    result = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "cycles": args.cycles,
        "initial_boot": initial_boot,
        "unexpected_reboots_during_run": boot_events,
        "brownout_resets_during_run": delta_brownouts,
        "passed_zero_brownouts": len(boot_events) == 0 and delta_brownouts == 0,
    }
    out_path = os.path.join(LOG_DIR, "brownout_stress.json")
    with open(out_path, "w") as f:
        json.dump(result, f, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
