# SPDX-License-Identifier: MIT
"""Offline IMU interpolation between measured T_world_imu poses, using the mesh extra."""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import Trajectory, nanoseconds, vector
from .session import read_json, read_jsonl, write_json, write_jsonl

# Farther than this from the straight path between two anchors is not hand motion.
MAX_SHIFT_M, MAX_TURN_DEG = 0.05, 5.0


def imu_intervals(track: Trajectory, samples, *, acceleration_unit, max_imu_gap_ns=20_000_000):
    """Return int64 times, positions and wxyz rotations without changing any pose anchor.

    The rig must be the IMU itself, with samples in its body frame and timebase.
    Gyro rates are radians per second. Specific force includes the gravity response.
    The caller must publish a distinct trajectory revision and replay all sensors.
    """
    limit = nanoseconds(max_imu_gap_ns)
    if acceleration_unit not in ("g", "m/s^2") or not limit:
        raise ValueError("Expected a declared IMU acceleration unit and a positive time limit")
    t = np.asarray(track.times, dtype=np.int64)
    if len(t) < 2 or np.max(np.diff(t)) > track.max_gap_ns:
        raise ValueError("Need at least two anchors without a large pose gap")
    rows = list(samples)
    imu = np.array([nanoseconds(row["timestamp_ns"]) for row in rows], dtype=np.int64)
    if len(imu) < 2 or np.any(imu[1:] <= imu[:-1]):
        raise ValueError("IMU times must strictly increase")
    if imu[0] > t[0] or imu[-1] < t[-1]:
        raise ValueError("IMU samples must bracket the complete trajectory")
    keep = slice(imu.searchsorted(t[0], side="right") - 1, imu.searchsorted(t[-1]) + 1)
    imu, rows = imu[keep], rows[keep]
    if np.max(np.diff(imu)) > limit:
        raise ValueError("IMU interpolation gap exceeds the limit")
    stamps = np.union1d(imu[(imu > t[0]) & (imu < t[-1])], t)
    anchors = np.searchsorted(stamps, t)
    i = np.minimum(imu.searchsorted(stamps, side="right") - 1, len(imu) - 2)
    u = ((stamps - imu[i]) / (imu[i + 1] - imu[i]))[:, None]

    def interpolate(field):
        data = np.array([vector(row[field], 3) for row in rows])
        return data[i] + u * (data[i + 1] - data[i])

    dt = np.diff(stamps)[:, None] * 1e-9
    gyro = interpolate("angular_velocity_rad_s")
    increments = Rotation.from_rotvec(0.5 * dt * (gyro[1:] + gyro[:-1])).as_matrix()
    integrated = np.empty((len(stamps), 3, 3))
    integrated[0] = np.eye(3)
    for j, delta in enumerate(increments):
        integrated[j + 1] = integrated[j] @ delta

    index = np.minimum(t.searchsorted(stamps, side="right") - 1, len(t) - 2)
    fraction = ((stamps - t[index]) / (t[index + 1] - t[index]))[:, None]
    xyz = np.array([p.translation for p in track.poses])
    wxyz = np.array([p.quaternion_wxyz for p in track.poses])
    reference = Rotation.from_quat(wxyz[:, [1, 2, 3, 0]])
    spin = Rotation.from_matrix(integrated)
    # Distribute each interval's endpoint error in world space.
    offset = reference * spin[anchors].inv()
    error = (offset[1:] * offset[:-1].inv()).as_rotvec()
    orientation = Rotation.from_rotvec(fraction * error[index]) * offset[index] * spin
    result = orientation.as_quat()[:, [3, 0, 1, 2]]
    result[anchors] = wxyz

    force = interpolate("linear_acceleration")
    if acceleration_unit == "g":
        force *= 9.80665
    acceleration = orientation.apply(force) - [0.0, 0.0, 9.80665]
    # Reset velocity at each anchor. The endpoint constraint supplies initial velocity.
    def integrate(values):
        total = np.vstack((np.zeros(3), np.cumsum(values, axis=0)))
        return total - total[anchors[index]]

    step = (acceleration[:-1] + acceleration[1:]) * 0.5 * dt
    velocity = integrate(step)
    displacements = (velocity[:-1] + 0.5 * step) * dt
    distance = np.vstack((np.zeros(3), np.cumsum(displacements, axis=0)))
    residual = xyz - distance[anchors]
    positions = distance + residual[index] + fraction * (residual[index + 1] - residual[index])
    positions[anchors] = xyz
    if not np.isfinite(positions).all() or not np.isfinite(result).all():
        raise ValueError("Invalid integrated pose")
    return stamps, positions, result


def imu_rate_poses(trajectory: Path, recording: Path) -> dict:
    """Add poses at the IMU times of a recording to a trajectory directory not yet in use.

    The anchors move to anchors.jsonl and keep their poses and revision in
    trajectory.jsonl. Nothing is written when the streams cannot be combined.
    """
    source = read_json(trajectory / "trajectory-source.json")
    if source.get("tracked_frame") != "imu":
        raise ValueError("The trajectory does not track the IMU frame")
    rows = list(read_jsonl(trajectory / "trajectory.jsonl"))
    track = Trajectory(rows)
    unit = read_json(recording / "recording.json")["imu"].get("linear_acceleration_unit")
    stamps, xyz, wxyz = imu_intervals(track, read_jsonl(recording / "imu.jsonl"),
                                      acceleration_unit=unit)
    added = ~np.isin(stamps, np.asarray(track.times, dtype=np.int64))
    straight = [track.at(int(s)) for s in stamps[added]]
    shift = np.linalg.norm(xyz[added] - [p.translation for p in straight], axis=1)
    direct = Rotation.from_quat(np.array([p.quaternion_wxyz for p in straight])[:, [1, 2, 3, 0]])
    turn = np.degrees((Rotation.from_quat(wxyz[added][:, [1, 2, 3, 0]]) * direct.inv()).magnitude())
    if not added.any() or shift.max() > MAX_SHIFT_M or turn.max() > MAX_TURN_DEG:
        raise ValueError("IMU poses leave the path between anchors by up to "
                         f"{shift.max(initial=0) * 1000:.0f} mm and {turn.max(initial=0):.1f} deg; "
                         "check the IMU frame, units and clock")
    revision = rows[0]["revision"]
    anchors = {row["timestamp_ns"]: row for row in rows}
    write_jsonl(trajectory / "imu-rate.jsonl",
                (anchors.get(int(s)) or
                 {"timestamp_ns": int(s), "revision": revision, "translation": p.tolist(),
                  "quaternion_wxyz": q.tolist()} for s, p, q in zip(stamps, xyz, wxyz)))
    os.replace(trajectory / "trajectory.jsonl", trajectory / "anchors.jsonl")
    os.replace(trajectory / "imu-rate.jsonl", trajectory / "trajectory.jsonl")
    report = {"used": True, "anchors": len(rows), "poses": len(stamps),
              "acceleration_unit": unit,
              "median_shift_mm": round(float(np.median(shift)) * 1000, 3),
              "max_shift_mm": round(float(shift.max()) * 1000, 3),
              "median_turn_deg": round(float(np.median(turn)), 4),
              "max_turn_deg": round(float(turn.max()), 4)}
    write_json(trajectory / "trajectory-source.json", {
        **source, "poses": len(stamps),
        "interpolation": "IMU rates and specific force between the anchors in anchors.jsonl",
        "imu_poses": report})
    return report
