# SPDX-License-Identifier: MIT
"""Analytic checks for IMU interpolation in an offset sensor rig."""

import importlib.util
import math
import unittest

from splatrig.geometry import Pose, Trajectory


@unittest.skipUnless(all(importlib.util.find_spec(name) for name in ("numpy", "scipy")),
                     "install the mesh extra")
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
