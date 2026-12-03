# SPDX-License-Identifier: MIT
"""Livox CustomMsg frames read straight from their serialized (CDR) form.

rclpy turns every point of a received CustomMsg into a Python object. For the
Mid-360S that is about 20,000 points per frame, 33 ms of deserialization at 10 Hz,
a third of a core in the live console before it has used a single point. The
console therefore subscribes to the serialized message and reads the fields at
their fixed offsets with numpy, then packs what it needs from whole arrays.

CustomMsg is std_msgs/Header, uint64 timebase, uint32 point_num, uint8 lidar_id,
uint8[3] rsvd and a sequence of CustomPoint (uint32 offset_time, float32 x, y,
z, uint8 reflectivity, tag, line). In little-endian CDR each point takes 19
bytes and the next begins on a 4-byte boundary, so points are 20 bytes apart.

numpy comes with ROS 2 (rosidl_generator_py depends on it), and only the live
console, which needs ROS, imports this module; the offline core does not.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import struct

POINT_STRIDE = 20
CDR_LITTLE_ENDIAN = (b"\x00\x01", b"\x00\x03")  # CDR_LE and PL_CDR_LE representations


def _align(position: int, size: int) -> int:
    return (position + size - 1) // size * size


@dataclass
class Frame:
    sec: int
    nanosec: int
    frame_id: str
    timebase: int
    lidar_id: int
    points: object  # numpy structured array: offset_time, x, y, z, reflectivity, tag, line


def point_dtype():
    import numpy as np
    return np.dtype({"names": ["offset_time", "x", "y", "z", "reflectivity", "tag", "line"],
                     "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                     "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": 19})


def parse(raw: bytes) -> Frame:
    """One serialized CustomMsg -> Frame; the points are a view of `raw`."""
    import numpy as np
    if bytes(raw[:2]) not in CDR_LITTLE_ENDIAN:
        raise ValueError("expected a little-endian CDR CustomMsg")
    body = memoryview(raw)[4:]  # CDR alignment counts from after the 4-byte header
    sec, nanosec, length = struct.unpack_from("<iII", body, 0)
    frame_id = bytes(body[12:12 + max(0, length - 1)]).decode("utf-8", "replace")
    position = _align(12 + length, 8)
    timebase, = struct.unpack_from("<Q", body, position)
    position += 12  # timebase, point_num
    lidar_id = body[position]
    position = _align(position + 4, 4)  # lidar_id and rsvd[3]
    count, = struct.unpack_from("<I", body, position)
    position += 4
    end = position + (count - 1) * POINT_STRIDE + 19 if count else position
    if end > len(body):
        raise ValueError(f"CustomMsg of {len(raw)} bytes is too short for {count} points")
    if count:
        points = np.ndarray((count,), point_dtype(), buffer=body, offset=position,
                            strides=(POINT_STRIDE,))
    else:
        points = np.zeros(0, point_dtype())
    return Frame(sec, nanosec, frame_id, timebase, lidar_id, points)


def returned(points):
    """Points with a return; the driver reports none as (0, 0, 0)."""
    return points[(points["x"] != 0) | (points["y"] != 0) | (points["z"] != 0)]


def timed_points(points) -> tuple[bytes, int]:
    """Like glim.pack_timed_points: float32 x, y, z, intensity, t (s after timebase)."""
    import numpy as np
    kept = returned(points)
    out = np.empty((len(kept), 5), "<f4")
    out[:, 0], out[:, 1], out[:, 2] = kept["x"], kept["y"], kept["z"]
    out[:, 3] = kept["reflectivity"]
    out[:, 4] = kept["offset_time"].astype(np.float64) * 1e-9
    return out.tobytes(), len(kept)


def view_points(points) -> tuple[bytes, int]:
    """Like rosview.pack_points: float32 x, y, z, intensity of the returned points."""
    import numpy as np
    kept = returned(points)
    out = np.empty((len(kept), 4), "<f4")
    out[:, 0], out[:, 1], out[:, 2] = kept["x"], kept["y"], kept["z"]
    out[:, 3] = kept["reflectivity"]
    return out.tobytes(), len(kept)


def offset_steps(points) -> tuple[Counter, bool]:
    """Counter of steps between consecutive offset times, and whether any runs
    backwards or out of the int32 range (as LidarState.add_frame computes)."""
    import numpy as np
    offsets = points["offset_time"].astype(np.int64)
    if len(offsets) < 2:
        return Counter(), bool(len(offsets)) and int(offsets.max()) >= 2**31
    steps = np.diff(offsets)
    values, counts = np.unique(steps, return_counts=True)
    backwards = bool((steps < 0).any()) or int(offsets.max()) >= 2**31
    return Counter(dict(zip(values.tolist(), counts.tolist()))), backwards
