# SPDX-License-Identifier: MIT
"""Livox Mid-360 series UDP datagrams to the messages livox.convert() reads.

A recorder that keeps the LiDAR's datagrams unchanged (a phone on the LiDAR's
Ethernet, with no ROS driver in between) hands this module (kind, receive_ns,
payload) tuples in arrival order, kind being "point" or "imu". They are put
together the way livox_ros_driver2 publishes them: point datagrams gathered
into frames of a fixed length whose points carry an offset from the frame's
first datagram, IMU datagrams one message each with the accelerometer in g.

Unlike a bag, a datagram says which clock stamped it (time type) and counts
itself, so the clock source is read instead of inferred and every datagram that
did not arrive is counted. Nothing here imports ROS.

Layout: Livox Mid-360 protocol, 36-byte header. The header's time interval is
the length of the whole datagram in units of 0.1 us; a Mid-360S sends 4750 for
96 points, 4947 ns from one point to the next. The datagram counter runs on
across frames and wraps at 65536.
"""

from __future__ import annotations

from pathlib import Path
import struct
from types import SimpleNamespace
import zlib

HEADER = struct.Struct("<BHHHHBBB12sIQ")
IMU = struct.Struct("<6f")  # gyroscope x, y, z in rad/s, then accelerometer x, y, z in g
# Data type -> (record, meters per coordinate unit).
POINTS = {1: (struct.Struct("<iiiBB"), 0.001), 2: (struct.Struct("<hhhBB"), 0.01)}
TIME_TYPES = {0: "device_power_on", 1: "ptp", 2: "gps"}
LINES = 4  # the driver numbers a Mid-360's points 0-3 in turn
FRAME_ID = "livox_frame"
KINDS = ("point", "imu")


class Point:
    __slots__ = ("x", "y", "z", "reflectivity", "tag", "line", "offset_time")

    def __init__(self, x, y, z, reflectivity, tag, line, offset_time):
        self.x, self.y, self.z = x, y, z
        self.reflectivity, self.tag, self.line, self.offset_time = reflectivity, tag, line, offset_time


class Counts:
    """What a run of datagrams held, by kind; filled while messages() is read."""

    def __init__(self):
        self.kinds = {kind: {"datagrams": 0, "lost_by_counter": 0, "malformed": 0,
                             "checksum_invalid": 0, "timestamps_not_increasing": 0,
                             "data_types": set()} for kind in KINDS}
        self.time_types = set()
        self.last_counter = dict.fromkeys(KINDS)
        self.last_time = dict.fromkeys(KINDS)

    def clock(self) -> dict:
        if len(self.time_types) != 1:
            return {"status": "indeterminate", "reason": "no datagram was read"}
        time_type = next(iter(self.time_types))
        return {"status": TIME_TYPES.get(time_type, "unknown"), "time_type": time_type,
                "source": "time type in each datagram header"}

    def report(self) -> dict:
        return {kind: {**values, "data_types": sorted(values["data_types"])}
                for kind, values in self.kinds.items()}


def header(payload: bytes) -> dict:
    """Fields of a point or IMU datagram header; ValueError when it is not one."""
    if len(payload) < HEADER.size:
        raise ValueError("shorter than the 36-byte header")
    version, length, interval, samples, counter, _, data_type, time_type, _, crc, timestamp = \
        HEADER.unpack_from(payload)
    if version != 0 or length != len(payload):
        raise ValueError(f"version {version}, stated length {length}, actual {len(payload)}")
    # A Mid-360S leaves the checksum of point datagrams at zero.
    return {"time_interval": interval, "samples": samples, "counter": counter,
            "data_type": data_type, "time_type": time_type, "timestamp_ns": timestamp,
            "checksum_ok": crc == 0 or crc == zlib.crc32(payload[28:])}


def stamp(timestamp_ns: int, frame_id: str = FRAME_ID):
    return SimpleNamespace(frame_id=frame_id, stamp=SimpleNamespace(
        sec=timestamp_ns // 1_000_000_000, nanosec=timestamp_ns % 1_000_000_000))


def _accept(counts: Counts, kind: str, payload: bytes) -> dict | None:
    """The header of a datagram to use, after counting it; None for one left out."""
    tally = counts.kinds[kind]
    try:
        fields = header(payload)
    except ValueError:
        tally["malformed"] += 1
        return None
    if not fields["checksum_ok"]:
        tally["checksum_invalid"] += 1
        return None
    previous = counts.last_counter[kind]
    if previous is not None:
        step = (fields["counter"] - previous) & 0xFFFF
        tally["lost_by_counter"] += step - 1 if 0 < step < 0x8000 else 0
    counts.last_counter[kind] = fields["counter"]
    counts.time_types.add(fields["time_type"])
    if len(counts.time_types) > 1:
        raise ValueError("The LiDAR changed its time source during the recording "
                         f"(time types {sorted(counts.time_types)}); its timestamps are not one clock")
    last = counts.last_time[kind]
    if last is not None and fields["timestamp_ns"] <= last:
        tally["timestamps_not_increasing"] += 1
        return None
    counts.last_time[kind] = fields["timestamp_ns"]
    tally["datagrams"] += 1
    tally["data_types"].add(fields["data_type"])
    return fields


def messages(datagrams, *, counts: Counts | None = None, frame_ns: int = 100_000_000,
             points: bool = True, lidar_topic="/livox/lidar", imu_topic="/livox/imu"):
    """Yield (topic, receive_ns, message) as livox.read_bag() does for a driver's bag.

    A frame is published when the first datagram past its length arrives, and the
    last one when the datagrams end. Datagrams that are malformed, fail their
    checksum or do not advance their stream's clock are left out and counted.
    points=False reads the IMU alone.
    """
    counts = counts if counts is not None else Counts()
    frame = base = received = None
    for kind, receive_ns, payload in datagrams:
        if kind not in KINDS or (kind == "point" and not points):
            continue
        fields = _accept(counts, kind, payload)
        if fields is None:
            continue
        time = fields["timestamp_ns"]
        if kind == "imu":
            if fields["data_type"] != 0 or len(payload) < HEADER.size + IMU.size:
                counts.kinds[kind]["datagrams"] -= 1
                counts.kinds[kind]["malformed"] += 1
                continue
            gx, gy, gz, ax, ay, az = IMU.unpack_from(payload, HEADER.size)
            yield imu_topic, receive_ns, SimpleNamespace(
                header=stamp(time), angular_velocity=SimpleNamespace(x=gx, y=gy, z=gz),
                linear_acceleration=SimpleNamespace(x=ax, y=ay, z=az))
            continue
        if fields["data_type"] not in POINTS:
            raise ValueError(f"Point data type {fields['data_type']} is not supported; set the "
                             "LiDAR to Cartesian coordinates")
        record, scale = POINTS[fields["data_type"]]
        samples = fields["samples"]
        if not samples or len(payload) < HEADER.size + samples * record.size:
            counts.kinds[kind]["datagrams"] -= 1
            counts.kinds[kind]["malformed"] += 1
            continue
        if frame is not None and time - base >= frame_ns:
            yield lidar_topic, receive_ns, SimpleNamespace(header=stamp(base), timebase=base,
                                                           points=frame)
            frame = None
        if frame is None:
            frame, base = [], time
        interval = fields["time_interval"] * 100 // samples
        offset = time - base
        for index, (x, y, z, reflectivity, tag) in enumerate(
                record.iter_unpack(payload[HEADER.size:HEADER.size + samples * record.size])):
            frame.append(Point(x * scale, y * scale, z * scale, reflectivity, tag, index % LINES,
                               offset + index * interval))
        received = receive_ns
    if frame:
        yield lidar_topic, received, SimpleNamespace(header=stamp(base), timebase=base,
                                                     points=frame)


def receive_offset(datagrams) -> int:
    """Shortest receive time minus device timestamp over the datagrams given.

    The recorder's clock minus the LiDAR's, plus the quickest transit seen: a first
    guess for moving a recorder-side time into the LiDAR's clock, never a calibration.
    """
    closest = None
    for kind, receive_ns, payload in datagrams:
        if kind not in KINDS:
            continue
        try:
            fields = header(payload)
        except ValueError:
            continue
        if fields["checksum_ok"]:
            difference = receive_ns - fields["timestamp_ns"]
            closest = difference if closest is None else min(closest, difference)
    if closest is None:
        raise ValueError("No LiDAR datagram to compare the two clocks with")
    return closest


def import_datagrams(datagrams, destination: Path, source: Path) -> dict:
    """Datagrams to a SplatRig LiDAR recording: points.bin, imu.jsonl, recording.json."""
    from .livox import convert
    counts = Counts()
    return convert(messages(datagrams, counts=counts), destination, source, datagrams=counts)


class DatagramCapture:
    """A recording of unchanged LiDAR datagrams, with what its recorder knows of the camera.

    read() returns a fresh iterator of (kind, receive_ns, payload) on every call,
    with receive_ns already in the LiDAR's clock (see receive_offset). camera_start_ns
    is the recorder's first guess of when the camera began, in that clock.

    The recorder knows the camera's video only by its file name, which a camera
    reuses after its card is formatted or swapped. So processing requires the gyro
    fit to confirm the video instead of falling back to that guess.
    """

    clock_fit_required = True

    def __init__(self, folder: Path, read, *, camera_start_ns: int | None, start_method: str,
                 media=()):
        self.folder = Path(folder).resolve()
        self.read = read
        self.camera_start_ns = camera_start_ns
        self.start_method = start_method
        self.media = list(media)

    def messages(self, points: bool = True):
        return messages(self.read(), points=points)

    def import_lidar(self, destination: Path) -> dict:
        return import_datagrams(self.read(), destination, self.folder)
