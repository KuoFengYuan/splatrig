# SPDX-License-Identifier: MIT
"""Replay timed LiDAR beams and compare support across independent time windows."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .clock import Clock
from .depthmaps import rotation_matrix
from .geometry import Pose, Trajectory
from .pointlog import RECORD, read_header
from .session import local_file, read_json, read_jsonl

WINDOW_NS = 500_000_000
MAX_CELLS = 500_000_000
POINT = np.dtype([("ns", "<i8"), ("xyz", "<f4", 3), ("attributes", "u1", 4)])


def world_beams(track, mount, t, xyz):
    """Vectorized Trajectory.at(t).compose(mount), subtracting int64 anchors first."""
    times = np.asarray(track.times, dtype=np.int64)
    if np.any(t < times[0]) or np.any(t > times[-1]):
        raise ValueError("LiDAR timestamps outside trajectory")
    hi = np.searchsorted(times, t)
    lo = np.where(times[hi] == t, hi, hi - 1)
    gap = times[hi] - times[lo]
    if np.any(gap > track.max_gap_ns):
        raise ValueError("LiDAR interpolation exceeds maximum pose gap")
    w = ((t - times[lo]) / np.maximum(1, gap))[:, None]
    translations = np.array([p.translation for p in track.poses])
    rotations = np.array([p.quaternion_wxyz for p in track.poses])
    origin = translations[lo] + w * (translations[hi] - translations[lo])
    a, b = rotations[lo], rotations[hi]
    dots = np.sum(a * b, axis=1)
    b[dots < 0] *= -1
    q = a + w * (b - a)
    curved = np.abs(dots) <= 0.9995
    theta = np.arccos(np.abs(dots[curved]))[:, None]
    q[curved] = (np.sin((1 - w[curved]) * theta) * a[curved] +
                 np.sin(w[curved] * theta) * b[curved]) / np.sin(theta)
    rotation = Rotation.from_quat(q[:, [1, 2, 3, 0]])
    origin += rotation.apply(mount.translation)
    local = xyz @ np.asarray(rotation_matrix(mount.quaternion_wxyz)).T
    return origin, origin + rotation.apply(local)


def replay_beams(session: Path, report=None):
    meta = read_json(local_file(session, "capture-meta.json"))
    rig = read_json(local_file(session, "rig.json"))
    clock = Clock.from_dict(read_json(local_file(session, "clock.json"))).to_dict()
    rev = meta["pose_revision"]
    if (meta["schema_version"] != 1 or meta["source"] not in
            {"synthetic", "external", "gopro_max2_mid360"} or
            meta["trajectory_status"] not in {"live", "final"} or
            rig["status"] not in {"calibrated", "uncalibrated"}):
        raise ValueError("Invalid session metadata or calibration status")
    if (meta["world_up"], meta["units"], meta["point_frame"]) != ("+Z", "meters", "lidar"):
        raise ValueError("Expected +Z world, metres and LiDAR frame returns")
    rows = list(read_jsonl(local_file(session, "trajectory.jsonl")))
    if type(rev) is not int or rev < 0 or any(type(r["revision"]) is not int or
                                   r["revision"] != rev for r in rows):
        raise ValueError("LiDAR trajectory revision mismatch")
    track = Trajectory(rows, meta.get("max_pose_gap_ns", 200_000_000))
    mount = Pose.from_dict(rig["T_rig_lidar"])
    path = local_file(session, "points.bin")
    header, offset, count = read_header(path)
    if (session / "points.jsonl").exists() or not count or POINT.itemsize != RECORD.size:
        raise ValueError("Expected one nonempty binary LiDAR point log")
    if header.get("frame", "lidar") != "lidar" or header.get("units", "meters") != "meters":
        raise ValueError("Invalid LiDAR frame or units")
    if report is not None and (rev != report["pose_revision"] or count != report["raw_points"]
            or len(rows) != report["trajectory_samples"] or report["clock"] != clock):
        raise ValueError("LiDAR session and map differ in revision, size or clock")
    data = np.memmap(path, mode="r", offset=offset, dtype=POINT)
    origins, ends = np.empty((2, count, 3), dtype=np.float32)
    for i in range(0, count, 250000):
        batch = data[i:i + 250000]
        if not np.isfinite(batch["xyz"]).all() or np.any(~batch["xyz"].any(axis=1)):
            raise ValueError("Invalid or zero LiDAR return")
        o, p = world_beams(track, mount, batch["ns"], batch["xyz"])
        origins[i:i + len(o)] = o
        ends[i:i + len(o)] = p
    t = data["ns"].copy()
    if np.any(t[1:] < t[:-1]):
        order = np.argsort(t, kind="stable")
        origins, ends, t = origins[order], ends[order], t[order]
    info = dict(pose_revision=rev, synthetic=meta["source"] == "synthetic",
                provisional=meta["trajectory_status"] != "final" or
                rig["status"] != "calibrated" or clock["status"] != "calibrated",
                clock_status=clock["status"], raw_points=count, world_up="+Z", units="meters",
                time_range_ns=[int(t[0]), int(t[-1])])
    if report is not None:
        info["provisional"] |= report.get("provisional", True)
    return origins, ends, t, info


class Visibility:
    """Count a cell at most once per time window for occupied and free evidence."""

    def __init__(self, origins, ends, times, voxel):
        self.cell = max(0.04, 1.5 * voxel)
        self.margin = max(.10, 2.5 * self.cell)
        self.low = np.minimum(origins.min(axis=0), ends.min(axis=0)) - 2 * self.cell
        high = np.maximum(origins.max(axis=0), ends.max(axis=0))
        extent = (high.astype(float) - self.low) / self.cell
        if not np.isfinite(extent).all() or np.any(extent > MAX_CELLS):
            raise ValueError("Invalid visibility extent or cell budget exceeded")
        self.shape = np.ceil(extent).astype(np.int64) + 2
        if math.prod(map(int, self.shape)) > MAX_CELLS:
            raise ValueError("Visibility grid exceeds cell budget. Increase voxel size.")
        self.strides = np.array([self.shape[1] * self.shape[2], self.shape[2], 1], np.int32)
        ids = self.indices(ends)
        occupied = np.unique(ids)
        size = len(occupied) + 1
        self.grid = np.zeros(int(np.prod(self.shape)), dtype=np.int32)
        self.grid[occupied] = np.arange(1, size)
        self.seen = np.zeros(size, np.int32)
        self.free = np.zeros(size, np.int32)
        crossed = np.zeros(size, bool)
        windows = (times - times[0]) // WINDOW_NS
        boundaries = np.r_[0, np.flatnonzero(windows[1:] != windows[:-1]) + 1, len(times)]
        for begin, end in zip(boundaries[:-1], boundaries[1:]):
            cells = np.unique(self.grid[ids[begin:end]])
            self.seen[cells] += 1
            crossed.fill(False)
            for i in range(begin, end, 50000):
                part = slice(i, min(i + 50000, end))
                self.trace(origins[part], ends[part], crossed)
            # A measured surface takes precedence over grazing rays in its own window.
            crossed[cells] = False
            self.free += crossed
        self.free[0] = 0
        self.rejected = (self.free >= 3) & (self.free > self.seen * 0.7)
        self.rejected |= (self.seen == 1) & (self.free >= 2)
        self.windows = len(boundaries) - 1
        self.keep = ~self.rejected[self.grid[ids]]

    def indices(self, xyz):
        return ((xyz - self.low) / self.cell).astype(np.int32) @ self.strides

    def trace(self, origins, ends, crossed):
        delta = ends - origins
        distance = np.linalg.norm(delta, axis=1)
        if np.any(distance <= 0):
            raise ValueError("Zero length beam in world coordinates")
        direction = delta / distance[:, None]
        eye = (origins - self.low) / self.cell
        # Sample at one-cell intervals. Never vote within the endpoint uncertainty band.
        limits = (distance - self.margin) / self.cell
        for start in range(1, int(limits.max()) + 1, 32):
            take = limits >= start
            steps = np.arange(start, start + 32, dtype=np.float32)
            index = 0
            for axis, stride in enumerate(self.strides):
                p = eye[take, axis, None] + direction[take, axis, None] * steps
                index = index + p.astype(np.int32) * stride
            crossed[self.grid[index[steps <= limits[take, None]]]] = True

    def reliable(self, xyz):
        inside = np.all((xyz >= self.low) & (xyz < self.low + (self.shape - 1) * self.cell), axis=1)
        valid = np.zeros(len(xyz), bool)
        cells = self.grid[self.indices(xyz[inside])]
        valid[inside] = (self.seen[cells] >= 2) & (self.free[cells] * 3 <= self.seen[cells])
        return valid

    def stats(self):
        return dict(window_ns=WINDOW_NS, windows=self.windows, cell_m=self.cell,
                    endpoint_margin_m=self.margin, occupied_cells=len(self.seen) - 1,
                    rejected_cells=int(self.rejected.sum()),
                    rejected_returns=int((~self.keep).sum()),
                    repeated_cells=int((self.seen >= 2).sum()))
