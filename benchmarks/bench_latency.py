"""
Camera-to-ESP32-PWM latency benchmark.

Measures:
  1. Vision pipeline processing time (camera read + MediaPipe 21 landmarks +
     3D angles + Gram-Schmidt palm frame + One Euro filter + slew limiter).
  2. Serial 0xAB ping round-trip time + ESP32 apply_us (when --serial is passed).

NOTE: Physical servo mechanical transit/deadband is NOT visible over UART alone;
document camera exposure + vision + serial + PWM update separately from full
mechanical shaft motion unless measured with a high-speed camera or encoder.
"""

import argparse
import json
import os
import sys
import time
from datetime import datetime, timezone

import cv2
import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VISION_DIR = os.path.join(REPO_ROOT, "vision")
LOG_DIR = os.path.join(REPO_ROOT, "logs")
sys.path.insert(0, VISION_DIR)

from hand_tracker import HandTracker, MIDDLE_MCP, hand_scale, palm_pose, to_array  # noqa: E402


def make_ping_packet(seq: int, targets) -> bytes:
    vals = [int(np.clip(t, 0, 180)) for t in targets]
    checksum = (seq + sum(vals)) & 0xFF
    return bytes([0xAB, seq & 0xFF] + vals + [checksum])


def run_latency_bench(serial_port: str | None, frames: int, camera_idx: int):
    os.makedirs(LOG_DIR, exist_ok=True)
    tracker = HandTracker(serial_port=None)
    tracker.cap.release()
    tracker.cap = cv2.VideoCapture(camera_idx)
    tracker.cap.set(cv2.CAP_PROP_FPS, 60)

    ser = None
    if serial_port:
        import serial
        ser = serial.Serial(serial_port, 115200, timeout=0.2)
        time.sleep(2.0)
        ser.reset_input_buffer()

    vision_ms = []
    rtt_ms = []
    esp_apply_us = []
    e2e_est_ms = []

    print(f"Show your hand to the camera. Capturing {frames} detected frames...")
    captured = 0
    seq = 0

    try:
        while captured < frames:
            t_cap0 = time.perf_counter()
            ok, frame = tracker.cap.read()
            if not ok:
                raise RuntimeError("Camera read failed.")

            frame = cv2.flip(frame, 1)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            rgb.flags.writeable = False
            results = tracker.hands.process(rgb)

            if results.multi_hand_landmarks:
                t_now = time.time()
                pts = to_array(results.multi_hand_landmarks[0].landmark)
                pts /= hand_scale(pts)
                flex = tracker.flexion(pts, t_now)
                roll, pitch, yaw = palm_pose(pts)
                roll = tracker.pose_filters[0](roll, t_now)
                pitch = tracker.pose_filters[1](pitch, t_now)
                yaw = tracker.pose_filters[2](yaw, t_now)
                grip = 1.0 - np.mean([flex[f] for f in ("index", "middle", "ring", "pinky")])
                desired = [
                    np.clip(yaw + 90, 0, 180),
                    np.clip(pitch + 90, 0, 180),
                    np.clip(flex["index"] * 180, 0, 180),
                    np.clip(roll + 90, 0, 180),
                    np.clip(grip * 180, 0, 180),
                ]
                targets = tracker.commander.update(desired)
                t_vis_end = time.perf_counter()
                v_ms = (t_vis_end - t_cap0) * 1000.0
                vision_ms.append(v_ms)

                if ser is not None:
                    pkt = make_ping_packet(seq, targets)
                    t_tx = time.perf_counter()
                    ser.write(pkt)
                    ser.flush()
                    line = ser.readline().decode(errors="ignore").strip()
                    t_rx = time.perf_counter()
                    if line.startswith("ACK "):
                        r_ms = (t_rx - t_tx) * 1000.0
                        rtt_ms.append(r_ms)
                        for tok in line.split():
                            if tok.startswith("apply_us="):
                                a_us = int(tok.split("=", 1)[1])
                                esp_apply_us.append(a_us)
                                e2e_est_ms.append(v_ms + (r_ms * 0.5) + (a_us / 1000.0))
                                break
                    seq = (seq + 1) & 0xFF

                captured += 1
                cv2.putText(
                    frame,
                    f"Captured {captured}/{frames} ({v_ms:.1f} ms)",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 0),
                    2,
                )

            cv2.imshow("Latency Benchmark", frame)
            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                break
    finally:
        tracker.cap.release()
        if ser is not None:
            ser.close()
        cv2.destroyAllWindows()

    summary = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "frames_measured": len(vision_ms),
        "serial_port": serial_port,
        "vision_pipeline_ms": {
            "mean": round(float(np.mean(vision_ms)), 3) if vision_ms else None,
            "p95": round(float(np.percentile(vision_ms, 95)), 3) if vision_ms else None,
            "max": round(float(np.max(vision_ms)), 3) if vision_ms else None,
        },
        "serial_rtt_ms": {
            "samples": len(rtt_ms),
            "mean": round(float(np.mean(rtt_ms)), 3) if rtt_ms else None,
            "p95": round(float(np.percentile(rtt_ms, 95)), 3) if rtt_ms else None,
        },
        "esp32_apply_us_mean": round(float(np.mean(esp_apply_us)), 2) if esp_apply_us else None,
        "camera_to_pwm_est_ms": {
            "mean": round(float(np.mean(e2e_est_ms)), 3) if e2e_est_ms else None,
            "p95": round(float(np.percentile(e2e_est_ms, 95)), 3) if e2e_est_ms else None,
            "max": round(float(np.max(e2e_est_ms)), 3) if e2e_est_ms else None,
        },
    }

    out_path = os.path.join(LOG_DIR, "latency_benchmark.json")
    with open(out_path, "w") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--serial", default=None, help="ESP32 COM port (e.g., COM5)")
    ap.add_argument("--frames", type=int, default=150)
    ap.add_argument("--camera", type=int, default=0)
    args = ap.parse_args()
    run_latency_bench(args.serial, args.frames, args.camera)
