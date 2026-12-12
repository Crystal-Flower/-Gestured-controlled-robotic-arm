"""Unit tests for distance-invariant angles, Gram-Schmidt palm frame, One Euro filter, and slew limiter."""

import math
import os
import sys
import unittest

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "vision"))

from hand_tracker import ArmCommander, OneEuroFilter, hand_scale, joint_angle, palm_pose  # noqa: E402


class TestVisionMath(unittest.TestCase):
    def test_joint_angle_is_scale_and_translation_invariant(self):
        pts = np.zeros((21, 3), dtype=np.float64)
        pts[5] = [0.0, 0.0, 0.0]
        pts[6] = [0.0, 1.0, 0.0]
        pts[8] = [1.0, 1.0, 0.0]  # 90 degrees at joint 6

        a1 = joint_angle(pts, 5, 6, 8)
        scaled = pts * 3.7 + np.array([12.0, -4.5, 2.1])
        a2 = joint_angle(scaled, 5, 6, 8)

        self.assertAlmostEqual(a1, 90.0, places=5)
        self.assertAlmostEqual(a2, 90.0, places=5)

    def test_palm_pose_gram_schmidt_zero_rotation(self):
        pts = np.zeros((21, 3), dtype=np.float64)
        pts[0] = [0.0, 0.0, 0.0]   # WRIST
        pts[9] = [0.0, 1.0, 0.0]   # MIDDLE_MCP (+y)
        pts[5] = [1.0, 0.9, 0.0]   # INDEX_MCP (non-orthogonal x component)
        pts[17] = [0.0, 0.8, 0.0]  # PINKY_MCP

        roll, pitch, yaw = palm_pose(pts)
        self.assertAlmostEqual(roll, 0.0, places=4)
        self.assertAlmostEqual(pitch, 0.0, places=4)
        self.assertAlmostEqual(yaw, 0.0, places=4)

    def test_one_euro_filter_reduces_stationary_noise(self):
        rng = np.random.default_rng(7)
        filt = OneEuroFilter(min_cutoff=1.0, beta=0.3, d_cutoff=1.0)
        noisy = [90.0 + float(rng.normal(0.0, 2.5)) for _ in range(100)]
        out = [filt(x, i * 0.02) for i, x in enumerate(noisy)]
        self.assertLess(np.std(out[20:]), np.std(noisy[20:]) * 0.75)

    def test_slew_limiter_and_packet_checksum(self):
        cmd = ArmCommander(n_joints=5, max_deg_per_sec=180.0)
        cmd.targets = [90.0] * 5
        cmd.t_prev -= 0.1  # simulate 100 ms elapsed -> max 18 deg step
        out = cmd.update([180.0, 0.0, 90.0, 90.0, 90.0])
        self.assertLessEqual(abs(out[0] - 90.0), 19.0)
        self.assertLessEqual(abs(out[1] - 90.0), 19.0)

        pkt = cmd.packet()
        self.assertEqual(len(pkt), 7)
        self.assertEqual(pkt[0], 0xAA)
        self.assertEqual(pkt[6], sum(pkt[1:6]) & 0xFF)


if __name__ == "__main__":
    unittest.main()
