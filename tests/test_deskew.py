# SPDX-License-Identifier: MIT
"""Analytic checks for IMU interpolation in an offset sensor rig."""

import importlib.util
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from splatrig.geometry import Pose, Trajectory

NUMERIC = all(importlib.util.find_spec(name) for name in ("numpy", "scipy"))


@unittest.skipUnless(NUMERIC, "install the mesh extra")
class InertialIntervalsTests(unittest.TestCase):
    start = 1_750_000_000_000_000_071

    def track(self, steps, pose):
        return Trajectory([dict(timestamp_ns=self.start + i * 10_000_000,
                                **pose(i * .01).to_dict()) for i in steps])

    def imu(self, steps):
        return [dict(timestamp_ns=self.start + i * 10_000_000,
                     angular_velocity_rad_s=[0., 0., 0.], linear_acceleration=[0., 0., 1.])
                for i in steps]

    def test_accelerating_turn_and_lidar_lever_arm(self):
        import numpy as np
        from splatrig.deskew import imu_intervals

        def pose(t):
            return Pose((0., 0., 0.), (math.cos(t*t), 0., 0., math.sin(t*t)))

        # Angle is 2*t**2. An IMU rotating around its origin senses only gravity.
        track = self.track([0, 10, 20], pose)
        samples = self.imu(range(-1, 22, 2))
        for i, row in zip(range(-1, 22, 2), samples):
            row["angular_velocity_rad_s"][2] = 4 * i * .01
        ts, x, q = imu_intervals(track, samples, acceleration_unit="g")
        self.assertEqual(list(ts - self.start), [i * 10_000_000 for i in
                         (0, 1, 3, 5, 7, 9, 10, 11, 13, 15, 17, 19, 20)])
        for ns, point, quat in zip(ts, x, q):
            dt = (int(ns) - self.start) * 1e-9
            actual = Pose(point, quat).compose(Pose((.3, 0., 0.), (1., 0., 0., 0.)))
            np.testing.assert_allclose(actual.transform((2., 0., 0.)),
                                       [2.3 * math.cos(2*dt*dt), 2.3 * math.sin(2*dt*dt), 0.],
                                       atol=1e-12, rtol=0)

    def test_acceleration_units_and_exact_boundaries(self):
        import numpy as np
        from splatrig.deskew import imu_intervals

        def pose(t):
            return Pose((3*t + t*t, 0., 1.), (1., 0., 0., 0.))

        track = self.track([0, 6, 17], pose)
        for unit, scale in (("m/s^2", 1.), ("g", 9.80665)):
            samples = self.imu(range(18))
            for row in samples:
                row["linear_acceleration"] = [2./scale, 0., 9.80665/scale]
            ts, xyz, q = imu_intervals(track, samples, acceleration_unit=unit)
            np.testing.assert_allclose(xyz, [pose(i*.01).translation for i in range(18)],
                                       rtol=0, atol=1e-12)
            indices = ts.searchsorted(track.times)
            np.testing.assert_array_equal(xyz[indices], [p.translation for p in track.poses])
            np.testing.assert_array_equal(q[indices], [p.quaternion_wxyz for p in track.poses])

    def test_reject_invalid_streams(self):
        from splatrig.deskew import imu_intervals

        track = self.track([0, 4], lambda t: Pose.identity())
        for steps in ([], [0], [1, 2, 3, 4], [0, 1, 2, 3], [0, 1, 4],
                      [0, 1, 1, 3, 4], [0, 2, 1, 3, 4]):
            with self.subTest(steps=steps), self.assertRaises(ValueError):
                imu_intervals(track, self.imu(steps), acceleration_unit="g")
        samples = self.imu(range(5))
        with self.assertRaises(ValueError):
            imu_intervals(track, samples, acceleration_unit="unknown")
        samples[2]["angular_velocity_rad_s"][1] = math.nan
        with self.assertRaises(ValueError):
            imu_intervals(track, samples, acceleration_unit="g")
        track.max_gap_ns = 30_000_000
        with self.assertRaisesRegex(ValueError, "pose gap"):
            imu_intervals(track, self.imu(range(5)), acceleration_unit="g")


class ImuRatePosesTests(unittest.TestCase):
    """The step that puts IMU-rate poses into a freshly imported trajectory."""
    start = InertialIntervalsTests.start

    def folders(self, root, rates, *, frame="imu", anchors=(0, 10, 20), angle=lambda t: 0.):
        from splatrig.session import write_json, write_jsonl
        trajectory, recording = Path(root) / "trajectory", Path(root) / "lidar"
        trajectory.mkdir()
        recording.mkdir()
        rows = [dict(timestamp_ns=self.start + i * 10_000_000, revision=4,
                     **Pose((0., 0., 0.), (math.cos(angle(i * .01) / 2), 0., 0.,
                                           math.sin(angle(i * .01) / 2))).to_dict())
                for i in anchors]
        write_jsonl(trajectory / "trajectory.jsonl", rows)
        write_json(trajectory / "trajectory-source.json",
                   {"poses": len(rows), "revision": 4, "trajectory_status": "final",
                    "tracked_frame": frame})
        write_json(recording / "recording.json", {"imu": {"linear_acceleration_unit": "g"}})
        write_jsonl(recording / "imu.jsonl",
                    (dict(timestamp_ns=self.start + i * 10_000_000,
                          angular_velocity_rad_s=[0., 0., rate], linear_acceleration=[0., 0., 1.])
                     for i, rate in rates))
        return trajectory, recording, rows

    def unchanged(self, trajectory, rows):
        from splatrig.session import read_jsonl
        self.assertEqual(list(read_jsonl(trajectory / "trajectory.jsonl")), rows)
        self.assertEqual(sorted(p.name for p in trajectory.iterdir()),
                         ["trajectory-source.json", "trajectory.jsonl"])

    @unittest.skipUnless(NUMERIC, "install the mesh extra")
    def test_poses_follow_the_turn_between_anchors_that_stay_where_they_were(self):
        from splatrig.pipeline import imu_poses
        from splatrig.session import read_json, read_jsonl

        with tempfile.TemporaryDirectory() as root:
            # Angle 2*t**2: the turn speeds up, so a straight line between anchors lags.
            trajectory, recording, rows = self.folders(
                root, [(i, 4 * i * .01) for i in range(-1, 22, 2)], angle=lambda t: 2 * t * t)
            straight = Trajectory(rows)
            report = imu_poses(trajectory, recording)
            self.assertEqual((report["used"], report["anchors"], report["poses"]), (True, 3, 13))
            self.assertEqual(list(read_jsonl(trajectory / "anchors.jsonl")), rows)
            dense = list(read_jsonl(trajectory / "trajectory.jsonl"))
            self.assertEqual({row["revision"] for row in dense}, {4})
            self.assertEqual([row for row in dense if row["timestamp_ns"] in straight.times], rows)
            track, when = Trajectory(dense), self.start + 50_000_000
            truth = 2 * .05 ** 2
            angle = lambda pose: 2 * math.atan2(pose.quaternion_wxyz[3], pose.quaternion_wxyz[0])
            self.assertAlmostEqual(angle(track.at(when)), truth, places=9)
            self.assertAlmostEqual(angle(straight.at(when)), 2 * truth, places=9)
            self.assertAlmostEqual(report["max_turn_deg"], math.degrees(truth), places=3)
            source = read_json(trajectory / "trajectory-source.json")
            self.assertEqual((source["poses"], source["revision"], source["imu_poses"]),
                             (13, 4, report))

    @unittest.skipUnless(NUMERIC, "install the mesh extra")
    def test_an_imu_that_does_not_fit_leaves_the_trajectory_as_it_was(self):
        from splatrig.deskew import imu_rate_poses
        from splatrig.pipeline import imu_poses

        still = [(i, 0.) for i in range(21)]
        swing = [(i, 8. if i % 10 < 5 else -8.) for i in range(21)]  # 23 degrees out and back
        cases = {"IMU frame": dict(rates=still, frame="lidar"),
                 "leave the path": dict(rates=swing),
                 "IMU": dict(rates=still[:15])}
        for reason, arguments in cases.items():
            with self.subTest(reason=reason), tempfile.TemporaryDirectory() as root:
                trajectory, recording, rows = self.folders(root, **arguments)
                with self.assertRaisesRegex(ValueError, reason):
                    imu_rate_poses(trajectory, recording)
                report = imu_poses(trajectory, recording)
                self.assertFalse(report["used"])
                self.assertIn(reason, report["reason"])
                self.unchanged(trajectory, rows)
        with tempfile.TemporaryDirectory() as root:
            trajectory, recording, rows = self.folders(root, still)
            (recording / "imu.jsonl").unlink()
            self.assertFalse(imu_poses(trajectory, recording)["used"])
            self.unchanged(trajectory, rows)

    def test_without_numpy_the_anchors_are_used_and_the_reason_is_reported(self):
        from splatrig.pipeline import imu_poses

        with tempfile.TemporaryDirectory() as root:
            trajectory, recording, rows = self.folders(root, [(i, 0.) for i in range(21)])
            with mock.patch.dict(sys.modules, {"splatrig.deskew": None}):
                report = imu_poses(trajectory, recording)
            self.assertEqual(report, {"used": False, "reason": "numpy and scipy are not installed"})
            self.unchanged(trajectory, rows)
