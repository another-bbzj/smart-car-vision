"""Unit tests for Tools/ring_lab/judge.py (strict roundabout pass/fail judge)."""
import math
import sys
import unittest
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "Tools" / "ring_lab"))
sys.path.insert(0, str(ROOT / "build" / "pvc-check" / "vision_track_lab"))

from track_scenarios import Track
import judge


def _line_poses(p0, p1, step=0.02):
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    d = p1 - p0
    dist = float(np.linalg.norm(d))
    yaw = math.atan2(d[1], d[0])
    n = max(2, int(dist / step) + 1)
    xs = np.linspace(p0[0], p1[0], n)
    ys = np.linspace(p0[1], p1[1], n)
    return [(float(x), float(y), yaw) for x, y in zip(xs, ys)]


def _arc_poses(center, radius, a0, a1, step=0.02):
    length = abs(a1 - a0) * radius
    n = max(2, int(length / step) + 1)
    angles = np.linspace(a0, a1, n)
    sign = 1.0 if a1 >= a0 else -1.0
    out = []
    for a in angles:
        x = center[0] + radius * math.cos(a)
        y = center[1] + radius * math.sin(a)
        yaw = a + sign * (math.pi / 2.0)
        out.append((float(x), float(y), float(yaw)))
    return out


class TestRingJudge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.track_right = Track("ring_right")
        cls.track_left = Track("ring_left")
        cls.gates_right = judge.build_scenario_gates("ring_right")
        cls.gates_left = judge.build_scenario_gates("ring_left")
        cls.fp_right = judge.default_footprint(cls.track_right.ppm)
        cls.fp_left = judge.default_footprint(cls.track_left.ppm)

    def _valid_poses(self, track):
        n = int(track.length / 0.02) + 1
        return [track.pose_at(s) for s in np.linspace(0.0, track.length, n)]

    def test_mirrored_valid_route_passes(self):
        res_r = judge.score(
            self._valid_poses(self.track_right),
            self.fp_right,
            self.gates_right,
            self.track_right.road_mask,
        )
        self.assertTrue(res_r["passed"], msg=f"Right route failed: {res_r}")
        self.assertEqual(res_r["reason"], "ok")
        self.assertEqual(res_r["entry_count"], 1)
        self.assertGreater(res_r["winding_deg"], 300.0)
        self.assertLess(res_r["winding_deg"], 460.0)
        self.assertGreater(res_r["min_clearance_m"], 0.05)
        self.assertLess(abs(res_r["rejoin_heading_err_deg"]), 10.0)

        res_l = judge.score(
            self._valid_poses(self.track_left),
            self.fp_left,
            self.gates_left,
            self.track_left.road_mask,
        )
        self.assertTrue(res_l["passed"], msg=f"Left route failed: {res_l}")
        self.assertEqual(res_l["reason"], "ok")
        self.assertEqual(res_l["entry_count"], 1)
        self.assertGreater(res_l["winding_deg"], 300.0)
        self.assertLess(res_l["winding_deg"], 460.0)
        self.assertAlmostEqual(res_r["min_clearance_m"], res_l["min_clearance_m"], delta=0.015)

    def test_skip_wrong_exit_and_second_lap_fail(self):
        # 1. Straight through (skips roundabout completely)
        straight = _line_poses((2.2, 2.2), (7.0, 2.2))
        res_straight = judge.score(straight, self.fp_right, self.gates_right, self.track_right.road_mask)
        self.assertFalse(res_straight["passed"])
        self.assertEqual(res_straight["reason"], "skipped_ring")

        # 2. Enters near mouth (turns right early into west leg going wrong direction CCW)
        near_mouth = (
            _line_poses((2.2, 2.2), (3.85, 2.2))
            + _arc_poses((4.5, 2.95), 0.75, -0.75 * math.pi, -0.5 * math.pi - 2.0 * math.pi)
            + _line_poses((4.5, 2.2), (7.0, 2.2))
        )
        res_near = judge.score(near_mouth, self.fp_right, self.gates_right, self.track_right.road_mask)
        self.assertFalse(res_near["passed"])
        self.assertIn(res_near["reason"], ("near_mouth", "wrong_direction", "hit_island", "off_road"))

        # 3. Reverse direction around ring (enters far mouth, loops backwards or exits back west)
        reverse_exit = (
            _line_poses((2.2, 2.2), (4.5, 2.2))
            + _arc_poses((4.5, 2.95), 0.75, -math.pi / 2.0, 1.32 * math.pi)
            + _line_poses((3.9, 2.2), (2.2, 2.2))
        )
        res_rev = judge.score(reverse_exit, self.fp_right, self.gates_right, self.track_right.road_mask)
        self.assertFalse(res_rev["passed"])
        self.assertIn(res_rev["reason"], ("reverse_exit", "off_road", "hit_island", "stopped_before_exit"))

        # 4. Double lap (loops twice before exiting)
        two_laps = (
            _line_poses((2.2, 2.2), (4.5, 2.2))
            + _arc_poses((4.5, 2.95), 0.75, -math.pi / 2.0, -math.pi / 2.0 + 4.0 * math.pi)
            + _line_poses((4.5, 2.2), (7.0, 2.2))
        )
        res_two = judge.score(two_laps, self.fp_right, self.gates_right, self.track_right.road_mask)
        self.assertFalse(res_two["passed"])
        self.assertEqual(res_two["reason"], "double_lap")
        self.assertGreaterEqual(res_two["entry_count"], 2)

        # 5. Touches / clips inner island (radius 0.54 m < inner island 0.525 + half car width 0.105 = 0.63 m)
        clip_island = (
            _line_poses((2.2, 2.2), (4.5, 2.2))
            + _arc_poses((4.5, 2.95), 0.58, -math.pi / 2.0, -math.pi / 2.0 + 2.0 * math.pi)
            + _line_poses((4.5, 2.2), (7.0, 2.2))
        )
        res_clip = judge.score(clip_island, self.fp_right, self.gates_right, self.track_right.road_mask)
        self.assertFalse(res_clip["passed"])
        self.assertTrue(res_clip["hit_island"])
        self.assertEqual(res_clip["reason"], "hit_island")

        # 6. Stops inside ring before exit
        stop_before_exit = (
            _line_poses((2.2, 2.2), (4.5, 2.2))
            + _arc_poses((4.5, 2.95), 0.75, -math.pi / 2.0, math.pi)
        )
        res_stop = judge.score(stop_before_exit, self.fp_right, self.gates_right, self.track_right.road_mask)
        self.assertFalse(res_stop["passed"])
        self.assertEqual(res_stop["reason"], "stopped_before_exit")

        # 7. Left mirror double-lap and skip also fail
        straight_l = _line_poses((2.2, 3.8), (7.0, 3.8))
        res_straight_l = judge.score(straight_l, self.fp_left, self.gates_left, self.track_left.road_mask)
        self.assertFalse(res_straight_l["passed"])
        self.assertEqual(res_straight_l["reason"], "skipped_ring")


if __name__ == "__main__":
    unittest.main()
