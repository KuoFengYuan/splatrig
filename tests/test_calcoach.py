# SPDX-License-Identifier: MIT
"""Guided calibration: steps judged from the LiDAR gyro."""
import math
import unittest

from splatrig.calcoach import CalibrationCoach, weakest_direction

RATE = 200.0  # Hz, as the Mid-360 IMU


class Feeder:
    def __init__(self, coach):
        self.coach, self.t = coach, 0.0

    def still(self, seconds, jitter_dps=1.0):
        for i in range(int(seconds * RATE)):
            j = math.radians(jitter_dps) * math.sin(i)
            self.sample((j, -j, j))

    def swing(self, axis, seconds, amplitude_deg=40.0, period_s=1.0):
        """Back-and-forth rotation about one LiDAR axis (0 X, 1 Y, 2 Z)."""
        for i in range(int(seconds * RATE)):
            phase = 2 * math.pi * i / RATE / period_s
            w = [0.0, 0.0, 0.0]
            w[axis] = math.radians(amplitude_deg) * 2 * math.pi / period_s * math.cos(phase)
            self.sample(w)

    def sample(self, w):
        self.coach.add_gyro(tuple(w), now=self.t)
        self.t += 1 / RATE


class CoachTests(unittest.TestCase):
    def test_full_sequence_reaches_done_and_calls_back(self):
        finished = []
        coach = CalibrationCoach(on_done=finished.append)
        coach.start("capture-1", now=0.0)
        feed = Feeder(coach)
        feed.still(1.0)
        self.assertEqual(coach.status(now=feed.t)["phase"], "still")
        feed.still(2.1)
        self.assertEqual(coach.status(now=feed.t)["phase"], "yaw")
        feed.swing(2, 3.0)  # about +Z: turn
        status = coach.status(now=feed.t)
        self.assertEqual(status["axes"]["yaw"], 1.0)
        self.assertEqual(status["phase"], "pitch")
        feed.swing(1, 3.0)
        self.assertEqual(coach.status(now=feed.t)["phase"], "roll")
        feed.swing(0, 3.0)
        status = coach.status(now=feed.t)
        self.assertEqual(status["phase"], "settle")
        self.assertGreater(status["spread"], 0.5)
        self.assertEqual(finished, [])
        feed.still(2.1)
        status = coach.status(now=feed.t)
        self.assertEqual((status["phase"], status["outcome"], status["active"]),
                         ("done", "done", False))
        self.assertEqual(finished, ["capture-1"])
        feed.swing(2, 1.0)  # samples after the end are ignored
        self.assertEqual(finished, ["capture-1"])

    def test_motion_resets_the_hold_and_turns_count_on_any_axis(self):
        coach = CalibrationCoach()
        coach.start(now=0.0)
        feed = Feeder(coach)
        feed.still(2.0)
        feed.swing(2, 0.3)  # moved before the hold was complete
        feed.still(2.0)
        self.assertEqual(coach.status(now=feed.t)["phase"], "still")
        feed.still(1.1)
        self.assertEqual(coach.status(now=feed.t)["phase"], "yaw")
        feed.swing(0, 3.0)  # rolling while asked to turn still counts for roll
        status = coach.status(now=feed.t)
        self.assertEqual((status["phase"], status["axes"]["roll"]), ("yaw", 1.0))

    def test_a_barely_turned_axis_asks_for_more(self):
        coach = CalibrationCoach(sweep_deg=100.0)
        coach.start(now=0.0)
        feed = Feeder(coach)
        feed.still(3.1)
        feed.swing(2, 6.0, amplitude_deg=60)
        feed.swing(1, 6.0, amplitude_deg=60)
        feed.swing(0, 1.5, amplitude_deg=20)  # enough sweep and peak, little energy
        status = coach.status(now=feed.t)
        self.assertEqual(status["axes"]["roll"], 1.0)
        self.assertLess(status["spread"], 0.1)
        self.assertEqual((status["phase"], status["weak_axis"]), ("more", "roll"))
        feed.swing(0, 4.0, amplitude_deg=60)
        self.assertEqual(coach.status(now=feed.t)["phase"], "settle")

    def test_cancel_and_timeout(self):
        finished = []
        coach = CalibrationCoach(max_s=5.0, on_done=finished.append)
        self.assertEqual(coach.status()["phase"], None)
        coach.start("a", now=0.0)
        self.assertTrue(coach.cancel())
        self.assertFalse(coach.cancel())
        self.assertEqual(coach.status(now=1.0)["outcome"], "cancelled")
        coach.start("b", now=0.0)
        Feeder(coach).swing(2, 6.0)
        status = coach.status(now=6.0)
        self.assertEqual((status["outcome"], status["active"]), ("timeout", False))
        coach.start("c", now=0.0)
        self.assertEqual(coach.status(now=10.0)["outcome"], "timeout")  # no IMU samples
        self.assertEqual(finished, [])
        coach.start("d", now=0.0)
        coach.clear()  # an active coach is not cleared
        self.assertTrue(coach.status(now=1.0)["active"])
        coach.cancel()
        coach.hand_off()
        self.assertTrue(coach.status(now=1.0)["handed_off"])
        coach.clear()
        self.assertEqual(coach.status(now=1.0), {"active": False, "phase": None, "outcome": None})

    def test_weakest_direction(self):
        scatter = [[4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 9.0]]
        direction = weakest_direction(scatter, 1.0)
        self.assertAlmostEqual(abs(direction[1]), 1.0)
        c, s = math.cos(0.3), math.sin(0.3)  # rotate about Z: the weak axis follows
        r = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
        rotated = [[sum(r[i][k] * scatter[k][m] * r[j][m] for k in range(3) for m in range(3))
                    for j in range(3)] for i in range(3)]
        direction = weakest_direction(rotated, 1.0)
        self.assertAlmostEqual(abs(direction[0]), s, places=9)
        self.assertAlmostEqual(abs(direction[1]), c, places=9)


if __name__ == "__main__":
    unittest.main()
