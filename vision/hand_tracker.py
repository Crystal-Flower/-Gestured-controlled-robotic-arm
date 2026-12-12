"""
Hand tracking -> robot arm command stream.

Improvements over the distance-heuristic version:
  - True joint angles from 3D vector geometry (scale/distance invariant)
  - Hand-size normalization so camera distance doesn't corrupt readings
  - One Euro filter: kills jitter without adding the lag a moving average would
  - Wrist orientation (roll/pitch/yaw) from the palm plane
  - Slew limiting so servos never get a step command they can't physically track
  - Interactive calibration for per-user range of motion
"""

import argparse
import cv2
import mediapipe as mp
import numpy as np
import math
import time
import json
import os
import socket

# Landmark indices: (mcp, pip, tip) per finger
FINGER_JOINTS = {
    "thumb":  (1, 2, 4),
    "index":  (5, 6, 8),
    "middle": (9, 10, 12),
    "ring":   (13, 14, 16),
    "pinky":  (17, 18, 20),
}
WRIST, MIDDLE_MCP, INDEX_MCP, PINKY_MCP = 0, 9, 5, 17
CALIB_PATH = "calibration.json"


class OneEuroFilter:
    """Adaptive low-pass filter. Heavy smoothing when still, light when moving fast,
    so you get steady servos at rest without sluggish response during motion."""

    def __init__(self, min_cutoff=1.0, beta=0.3, d_cutoff=1.0):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.x_prev = None
        self.dx_prev = 0.0
        self.t_prev = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.x_prev is None:
            self.x_prev, self.t_prev = x, t
            return x

        dt = max(t - self.t_prev, 1e-6)
        self.t_prev = t

        dx = (x - self.x_prev) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1 - a_d) * self.dx_prev
        self.dx_prev = dx_hat

        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(cutoff, dt)
        x_hat = a * x + (1 - a) * self.x_prev
        self.x_prev = x_hat
        return x_hat


def to_array(landmarks):
    return np.array([[lm.x, lm.y, lm.z] for lm in landmarks], dtype=np.float64)


def joint_angle(pts, a, b, c):
    """Interior angle at joint b, in degrees. Uses 3D vectors, so it is
    invariant to hand size, camera distance, and image translation."""
    v1 = pts[a] - pts[b]
    v2 = pts[c] - pts[b]
    denom = np.linalg.norm(v1) * np.linalg.norm(v2)
    if denom < 1e-9:
        return 180.0
    cos = np.clip(np.dot(v1, v2) / denom, -1.0, 1.0)
    return math.degrees(math.acos(cos))


def palm_pose(pts):
    """Wrist roll/pitch/yaw from the palm plane. Three extra DOF that the
    original version threw away entirely."""
    origin = pts[WRIST]
    x_axis = pts[INDEX_MCP] - pts[PINKY_MCP]
    y_axis = pts[MIDDLE_MCP] - origin

    z_axis = np.cross(x_axis, y_axis)
    x_axis = np.cross(y_axis, z_axis)

    for v in (x_axis, y_axis, z_axis):
        n = np.linalg.norm(v)
        if n > 1e-9:
            v /= n

    R = np.column_stack([x_axis, y_axis, z_axis])
    pitch = math.degrees(math.asin(np.clip(-R[2, 0], -1.0, 1.0)))
    if abs(R[2, 0]) < 0.9999:
        roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
        yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    else:
        roll = math.degrees(math.atan2(-R[1, 2], R[1, 1]))
        yaw = 0.0
    return roll, pitch, yaw


def hand_scale(pts):
    """Wrist-to-middle-MCP length. Divide positions by this and the readings
    stop caring how far you are from the lens."""
    return max(float(np.linalg.norm(pts[MIDDLE_MCP] - pts[WRIST])), 1e-6)


class ArmCommander:
    """Converts angles to servo targets with a slew limit. Real servos have a
    finite max speed; commanding a step they can't follow causes current spikes
    and overshoot. Rate-limiting in software is the cheap fix."""

    def __init__(self, n_joints=5, max_deg_per_sec=180.0):
        self.targets = [90.0] * n_joints
        self.max_rate = max_deg_per_sec
        self.t_prev = time.time()

    def update(self, desired):
        now = time.time()
        dt = now - self.t_prev
        self.t_prev = now
        max_step = self.max_rate * dt

        for i, d in enumerate(desired):
            delta = np.clip(d - self.targets[i], -max_step, max_step)
            self.targets[i] += delta
        return self.targets

    def packet(self):
        """Fixed-width frame for the ESP32. Start byte, payload, checksum —
        so a dropped byte can't desync the parser permanently."""
        vals = [int(np.clip(t, 0, 180)) for t in self.targets]
        checksum = sum(vals) & 0xFF
        return bytes([0xAA] + vals + [checksum])


class HandTracker:
    def __init__(self, serial_port=None, udp_port=5005):
        # UDP to the simulator. Fire-and-forget on purpose: if the sim is not
        # running, sendto() to localhost still succeeds and the tracker keeps
        # working. Vision should never block on a consumer being alive.
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_addr = ("127.0.0.1", udp_port)
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=1,
            model_complexity=1,
            min_detection_confidence=0.6,
            min_tracking_confidence=0.6,
        )
        self.mp_draw = mp.solutions.drawing_utils
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FPS, 60)

        self.filters = {name: OneEuroFilter() for name in FINGER_JOINTS}
        self.pose_filters = [OneEuroFilter(min_cutoff=0.8) for _ in range(3)]
        self.commander = ArmCommander()

        self.calib = self.load_calibration()
        self.serial = self.open_serial(serial_port)
        self.frame_times = []

    def open_serial(self, port):
        if not port:
            return None
        try:
            import serial
            s = serial.Serial(port, 115200, timeout=0)
            time.sleep(2.0)  # ESP32 resets on DTR; wait it out
            print(f"Serial open on {port}")
            return s
        except Exception as e:
            print(f"Serial unavailable ({e}) — running in preview mode")
            return None

    def load_calibration(self):
        if os.path.exists(CALIB_PATH):
            with open(CALIB_PATH) as f:
                return json.load(f)
        # Anatomical defaults: ~180 deg straight, ~35 deg fully curled
        return {name: {"open": 175.0, "closed": 40.0} for name in FINGER_JOINTS}

    def save_calibration(self):
        with open(CALIB_PATH, "w") as f:
            json.dump(self.calib, f, indent=2)
        print("Calibration saved.")

    def calibrate(self, pts, pose_key):
        """Press 'o' with hand flat, 'c' with a fist. Maps YOUR range of motion
        to the full servo travel instead of assuming fixed constants."""
        for name, (mcp, pip, tip) in FINGER_JOINTS.items():
            self.calib[name][pose_key] = joint_angle(pts, mcp, pip, tip)
        self.save_calibration()

    def flexion(self, pts, t):
        """Returns 0.0 (fully closed) to 1.0 (fully open) per finger."""
        out = {}
        for name, (mcp, pip, tip) in FINGER_JOINTS.items():
            raw = joint_angle(pts, mcp, pip, tip)
            smoothed = self.filters[name](raw, t)
            lo = self.calib[name]["closed"]
            hi = self.calib[name]["open"]
            span = hi - lo if abs(hi - lo) > 1e-6 else 1.0
            out[name] = float(np.clip((smoothed - lo) / span, 0.0, 1.0))
        return out

    def run(self):
        print("Running. 'o' = calibrate open, 'c' = calibrate closed, 'q' = quit.")
        while True:
            ok, frame = self.cap.read()
            if not ok:
                break

            t = time.time()
            frame = cv2.flip(frame, 1)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            rgb.flags.writeable = False  # avoids an internal copy in MediaPipe
            results = self.hands.process(rgb)

            key = cv2.waitKey(1) & 0xFF

            if results.multi_hand_landmarks:
                hand = results.multi_hand_landmarks[0]
                pts = to_array(hand.landmark)
                pts /= hand_scale(pts)

                if key == ord('o'):
                    self.calibrate(pts, "open")
                elif key == ord('c'):
                    self.calibrate(pts, "closed")

                flex = self.flexion(pts, t)
                roll, pitch, yaw = palm_pose(pts)
                roll = self.pose_filters[0](roll, t)
                pitch = self.pose_filters[1](pitch, t)
                yaw = self.pose_filters[2](yaw, t)

                grip = 1.0 - np.mean([flex[f] for f in
                                      ("index", "middle", "ring", "pinky")])

                desired = [
                    np.clip(yaw + 90, 0, 180),        # base rotation
                    np.clip(pitch + 90, 0, 180),      # shoulder
                    np.clip(flex["index"] * 180, 0, 180),   # elbow
                    np.clip(roll + 90, 0, 180),       # wrist roll
                    np.clip(grip * 180, 0, 180),      # gripper
                ]
                self.commander.update(desired)

                if self.serial:
                    self.serial.write(self.commander.packet())

                # Palm centroid, normalized to the frame. The sim maps this
                # into the arm's reachable box -- deliberately NOT done here,
                # so the tracker stays independent of any one robot's geometry.
                palm = pts[MIDDLE_MCP]
                self.udp.sendto(json.dumps({
                    "px": float(np.clip(palm[0] * 0.5 + 0.5, 0, 1)),
                    "py": float(np.clip(palm[1] * 0.5 + 0.5, 0, 1)),
                    "pz": float(np.clip(1.0 - (palm[2] * 0.5 + 0.5), 0, 1)),
                    "grip": float(grip),
                    "roll": roll, "pitch": pitch, "yaw": yaw,
                }).encode(), self.udp_addr)

                self.draw_hud(frame, flex, (roll, pitch, yaw), grip)
                self.mp_draw.draw_landmarks(
                    frame, hand, self.mp_hands.HAND_CONNECTIONS)

            self.frame_times.append(t)
            self.frame_times = self.frame_times[-30:]
            if len(self.frame_times) > 1:
                fps = len(self.frame_times) / (self.frame_times[-1] - self.frame_times[0])
                cv2.putText(frame, f"{fps:.0f} fps", (10, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 0), 2)

            cv2.imshow("Hand Tracker", frame)
            if key == ord('q'):
                break

        self.cap.release()
        if self.serial:
            self.serial.close()
        cv2.destroyAllWindows()

    def draw_hud(self, frame, flex, pose, grip):
        y = 30
        for name, val in flex.items():
            bar = int(val * 100)
            cv2.rectangle(frame, (110, y - 12), (110 + bar, y - 2), (0, 220, 0), -1)
            cv2.putText(frame, f"{name:<7}", (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            y += 24

        roll, pitch, yaw = pose
        cv2.putText(frame, f"rpy {roll:+.0f} {pitch:+.0f} {yaw:+.0f}", (10, y + 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
        cv2.putText(frame, f"grip {grip:.2f}", (10, y + 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="21-landmark hand tracker -> UDP / ESP32 serial")
    ap.add_argument("--serial", default=None, help="ESP32 serial port (e.g., COM5 or /dev/ttyUSB0)")
    ap.add_argument("--udp-port", type=int, default=5005, help="UDP port for arm_sim.py")
    args = ap.parse_args()
    HandTracker(serial_port=args.serial, udp_port=args.udp_port).run()
