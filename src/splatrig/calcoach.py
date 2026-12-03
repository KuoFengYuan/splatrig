# SPDX-License-Identifier: MIT
"""Guided rig calibration: steps for turning the fixed rig, judged by its own gyro.

The gyro calibration (gyrocal) needs a capture that starts and ends still and
turns the rig about all three axes. Instead of a timed script, the console feeds
the LiDAR IMU's angular velocity (rad/s, LiDAR axes: +X forward, +Y left, +Z up)
to this coach while recording, and the coach moves on when each step is done:

1. ``still``: hold still for `still_s`.
2. ``yaw``, ``pitch``, ``roll``: turn about +Z, +Y and +X in that order. Each is
   done once `sweep_deg` of rotation about that axis has been seen, with a peak of
   at least `peak_dps`. Turns count on every axis at any time, so an operator who
   mixes them is not held back.
3. ``more``: if the turns together still leave one direction weak, ask for more
   turning about it. Weak means the smallest over the largest eigenvalue of
   sum(w w^T) over moving samples is below `min_spread`. That is the quantity the
   calibration reports as its weakest singular value ratio and flags below 0.05.
4. ``settle``: hold still for `settle_s`. The coach is then ``done`` and calls
   `on_done`, and the console stops the recording and starts the calibration.

A coach that runs longer than `max_s` ends as ``timeout``. Meeting these targets
does not guarantee the fit: the calibration still checks the gyro correlation, the
residual and the lever arm offline.
"""

from __future__ import annotations

import math
import threading
import time

from .gyrocal import singular_values

AXES = (("yaw", 2), ("pitch", 1), ("roll", 0))


def weakest_direction(scatter, smallest: float):
    """Unit eigenvector of a symmetric 3x3 matrix for its smallest eigenvalue."""
    rows = [[scatter[i][j] - (smallest if i == j else 0.0) for j in range(3)] for i in range(3)]
    best, size = (0.0, 0.0, 1.0), 0.0
    for a, b in ((0, 1), (0, 2), (1, 2)):
        p, q = rows[a], rows[b]
        c = (p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0])
        n = math.sqrt(sum(v * v for v in c))
        if n > size:
            best, size = c, n
    return tuple(v / size for v in best) if size > 0 else best


class CalibrationCoach:
    def __init__(self, still_dps=4.0, still_s=3.0, settle_s=2.0, sweep_deg=360.0,
                 peak_dps=90.0, moving_dps=12.0, min_spread=0.1, max_s=120.0, on_done=None):
        self.still_dps, self.still_s, self.settle_s = still_dps, still_s, settle_s
        self.sweep_deg, self.peak_dps, self.moving_dps = sweep_deg, peak_dps, moving_dps
        self.min_spread, self.max_s = min_spread, max_s
        self.on_done = on_done
        self.lock = threading.Lock()
        self.active = False
        self.phase = None
        self.outcome = None
        self.error = None
        self.handed_off = False
        self.capture = None
        self.started = self.last = None
        self._reset()

    def _reset(self):
        self.still_for = 0.0
        self.swept = {name: 0.0 for name, _ in AXES}
        self.peak = {name: 0.0 for name, _ in AXES}
        self.scatter = [[0.0] * 3 for _ in range(3)]

    # ---------- session ----------
    def start(self, capture: str | None = None, now=None):
        with self.lock:
            self._reset()
            self.active, self.phase, self.outcome = True, "still", None
            self.capture, self.error, self.handed_off = capture, None, False
            self.started = time.time() if now is None else now
            self.last = None

    def cancel(self) -> bool:
        """End an active coach without calibrating; True if one was active."""
        with self.lock:
            if not self.active:
                return False
            self.active, self.outcome = False, "cancelled"
            return True

    def clear(self):
        """Forget a finished coach, e.g. when an ordinary scan starts."""
        with self.lock:
            if not self.active:
                self.phase = self.outcome = self.error = self.capture = None
                self.handed_off = False

    def hand_off(self):
        """The console has started the calibration job for this coach."""
        with self.lock:
            self.handed_off = True

    def fail(self, message: str):
        """Record why stopping or starting the calibration after `done` failed."""
        with self.lock:
            self.error = message

    # ---------- gyro ----------
    def add_gyro(self, w, now=None):
        """Feed one angular velocity sample (rad/s, LiDAR axes)."""
        now = time.time() if now is None else now
        finished = False
        with self.lock:
            if not self.active:
                return
            dt = 0.0 if self.last is None else min(max(now - self.last, 0.0), 0.05)
            self.last = now
            if now - self.started > self.max_s:
                self.active, self.phase, self.outcome = False, "timeout", "timeout"
                return
            rate = math.degrees(math.sqrt(sum(v * v for v in w)))
            if self.phase == "still":
                self.still_for = self.still_for + dt if rate < self.still_dps else 0.0
                if self.still_for >= self.still_s:
                    self.phase, self.still_for = self._next(), 0.0
                return
            if rate > self.moving_dps:
                for name, axis in AXES:
                    value = abs(math.degrees(w[axis]))
                    self.swept[name] += value * dt
                    self.peak[name] = max(self.peak[name], value)
                for i in range(3):
                    for j in range(3):
                        self.scatter[i][j] += w[i] * w[j]
            if self.phase == "settle":
                self.still_for = self.still_for + dt if rate < self.still_dps else 0.0
                if self.still_for >= self.settle_s:
                    self.active, self.phase, self.outcome = False, "done", "done"
                    finished = True
            else:
                self.phase = self._next()
                self.still_for = 0.0
        if finished and self.on_done:
            self.on_done(self.capture)

    def _axis_done(self, name) -> bool:
        return self.swept[name] >= self.sweep_deg and self.peak[name] >= self.peak_dps

    def _spread(self):
        values = singular_values(self.scatter)
        return (values[2] / values[0] if values[0] > 0 else 0.0), values[2]

    def _next(self) -> str:
        for name, _ in AXES:
            if not self._axis_done(name):
                return name
        return "more" if self._spread()[0] < self.min_spread else "settle"

    # ---------- status ----------
    def status(self, now=None) -> dict:
        now = time.time() if now is None else now
        with self.lock:
            if self.phase is None:
                return {"active": False, "phase": None, "outcome": None}
            if self.active and now - self.started > self.max_s:
                self.active, self.phase, self.outcome = False, "timeout", "timeout"
            spread, smallest = self._spread()
            axes = {name: round(min(1.0, min(self.swept[name] / self.sweep_deg,
                                             self.peak[name] / self.peak_dps)), 2)
                    for name, _ in AXES}
            weak = None
            if self.phase == "more":
                direction = weakest_direction(self.scatter, smallest)
                weak = max(AXES, key=lambda item: abs(direction[item[1]]))[0]
            hold = self.still_s if self.phase == "still" else self.settle_s
            end = now if self.active else (self.last or now)
            return {"active": self.active, "phase": self.phase, "outcome": self.outcome,
                    "capture": self.capture, "error": self.error,
                    "handed_off": self.handed_off,
                    "elapsed_s": round(end - self.started, 1), "max_s": self.max_s,
                    "still_s": round(self.still_for, 1), "hold_s": hold,
                    "axes": axes, "spread": round(spread, 3), "min_spread": self.min_spread,
                    "weak_axis": weak}
