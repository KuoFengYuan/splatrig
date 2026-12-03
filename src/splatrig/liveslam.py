# SPDX-License-Identifier: MIT
"""Live GLIM preview for the capture console: route, current pose and a voxel map.

The console republishes Livox frames as PointCloud2 with per-point time, starts
glim_rosnode, and accumulates GLIM's corrected per-scan clouds into a voxel map.
A voxel enters the map only when returns from two scans at least `confirm_s`
apart fall into it, so a person walking past or an arm swinging through the view
leaves no trail; returns within `near_m` of the sensor (the operator holding the
rig, its cable) are left out of the map but stay in the newest-scan view. The live
map is a preview: earlier voxels are not moved by later loop closures, so final
data comes from the offline run of the recorded bag.

The console grows the map and route only while a scan is being recorded. Between
scans it shows the newest scan and the pose, and the last scan's map and route
stay as they were when it stopped; grown while idle, they cost a core and took in
the drift of a rig carried around. `revision` changes with every change to the map
or route, so a page polls the status and downloads them only when they changed.

A console that dies without its cleanup (a second Ctrl+C, a closed terminal, a
crash) leaves glim_rosnode running in its own session, and a second GLIM then
publishes into the same topics. Each live folder therefore records its owner,
and a new console stops GLIM processes whose owner is gone.
"""

from __future__ import annotations

from collections import deque
import math
import os
from pathlib import Path
import shutil
import signal
import struct
import subprocess
import tempfile
import threading
import time

from .geometry import Pose

MAP_POINT = struct.Struct("<ffff")
GLIM_POINTS_TOPIC = "/splatrig/glim_points"
LIVE_PREFIX = "splatrig-glim-live-"
OWNER_FILE = "owner.pid"


def cloud_points(message):
    """Yield (x, y, z, intensity) from a PointCloud2 with float32 x/y/z(/intensity)."""
    offsets = {field.name: (field.offset, field.datatype) for field in message.fields}
    if any(offsets.get(name, (0, 0))[1] != 7 for name in ("x", "y", "z")):
        raise ValueError("PointCloud2 needs float32 x, y and z")
    data, step = bytes(message.data), message.point_step
    intensity = offsets.get("intensity")
    if intensity is not None and intensity[1] != 7:
        intensity = None
    if step == 16 and [offsets[k][0] for k in "xyz"] == [0, 4, 8] and \
            intensity is not None and intensity[0] == 12:
        yield from MAP_POINT.iter_unpack(data[:16 * (len(data) // 16)])
        return
    one = struct.Struct("<f")
    for start in range(0, len(data) - step + 1, step):
        yield (*(one.unpack_from(data, start + offsets[k][0])[0] for k in "xyz"),
               one.unpack_from(data, start + intensity[0])[0] if intensity else 0.0)


def cloud_bytes(message) -> bytes:
    """MAP_POINT records of a PointCloud2; GLIM's own layout is copied as it is."""
    offsets = {field.name: (field.offset, field.datatype) for field in message.fields}
    if message.point_step == MAP_POINT.size and \
            [offsets.get(k) for k in ("x", "y", "z", "intensity")] == [(0, 7), (4, 7), (8, 7),
                                                                     (12, 7)]:
        data = bytes(message.data)
        return data[:MAP_POINT.size * (len(data) // MAP_POINT.size)]
    return b"".join(MAP_POINT.pack(*point) for point in cloud_points(message))


def voxel_key(x: float, y: float, z: float, size: float) -> int:
    """One integer per voxel (21 bits per axis, about ±52 km at 5 cm)."""
    bias = 1 << 20
    return (((math.floor(x / size) + bias) << 42) | ((math.floor(y / size) + bias) << 21)
            | (math.floor(z / size) + bias))


class SlamState:
    """Trajectory and confirmed-voxel map from GLIM's live topics."""

    def __init__(self, voxel=0.05, max_voxels=3_000_000, camera: Pose | None = None,
                 near_m=0.6, confirm_s=0.5, pending_s=10.0, max_pending=1_000_000,
                 collecting=True):
        self.lock = threading.Lock()
        self.collecting = collecting  # whether scans and odometry grow the map and route
        # Unique per start, so a page left open across a console restart refetches.
        self.revision = time.time_ns() // 1_000_000
        self.voxel = voxel
        self.max_voxels = max_voxels
        self.camera = camera  # T_rig_sphere (rig = GLIM's IMU frame), if calibrated
        self.near_m = near_m
        self.confirm_s = confirm_s
        self.pending_s = pending_s
        self.max_pending = max_pending
        self.voxels = set()  # confirmed voxel keys
        self.pending = {}  # voxel key -> first return time, oldest first
        self.map = bytearray()
        self.dropped = 0
        self.route = bytearray()
        self.route_last = None
        self.pose = None
        self.odom_times = deque(maxlen=50)
        self.scans = 0
        self.latest = b""  # newest GLIM scan, map frame, MAP_POINT records
        self.publishers = None  # odometry publishers seen by ROS discovery

    def reset(self):
        """Forget the map, route, pose and scan, as for a new scan."""
        with self.lock:
            self.voxels, self.pending = set(), {}
            self.map, self.route = bytearray(), bytearray()
            self.route_last = self.pose = None
            self.odom_times.clear()
            self.latest, self.scans, self.dropped = b"", 0, 0
            self.revision += 1

    def collect(self, on: bool):
        """Start (a scan is recorded) or stop growing the map and route."""
        with self.lock:
            self.collecting = bool(on)

    def add_odometry(self, position, quaternion_wxyz, received=None):
        with self.lock:
            self.pose = Pose(position, quaternion_wxyz)
            self.odom_times.append(time.time() if received is None else received)
            if self.collecting and (self.route_last is None or
                                    math.dist(self.route_last, position) >= 0.02):
                self.route += struct.pack("<fff", *position)
                self.route_last = tuple(position)
                self.revision += 1

    def add_scan(self, points, received=None):
        """Add one map-frame scan of (x, y, z, intensity) points."""
        points = list(points)
        self.add_scan_bytes(struct.pack(f"<{4 * len(points)}f",
                                        *(v for p in points for v in p)), received)

    def add_scan_bytes(self, scan: bytes, received=None):
        """Add one map-frame scan of MAP_POINT records; the newest pose is taken as the
        sensor position. Between scans only the newest-scan view is updated."""
        now = time.time() if received is None else received
        new = bytearray()
        with self.lock:
            self.latest = scan
            self.scans += 1
            if not self.collecting:
                return
            origin = self.pose.translation if self.pose else None
            near = self.near_m ** 2
            voxels, pending, size = self.voxels, self.pending, self.voxel
            for x, y, z, i in MAP_POINT.iter_unpack(scan):
                if origin is not None and ((x - origin[0]) ** 2 + (y - origin[1]) ** 2 +
                                           (z - origin[2]) ** 2) < near:
                    continue
                key = voxel_key(x, y, z, size)
                if key in voxels:
                    continue
                first = pending.get(key)
                if first is None:
                    pending[key] = now
                    continue
                if now - first < self.confirm_s:
                    continue
                del pending[key]
                if len(voxels) >= self.max_voxels:
                    self.dropped += 1
                    continue
                voxels.add(key)
                new += MAP_POINT.pack(x, y, z, i)
            # Insertion order is first-return order: expire unconfirmed voxels from the front.
            while pending:
                key = next(iter(pending))
                if now - pending[key] <= self.pending_s and len(pending) <= self.max_pending:
                    break
                del pending[key]
            if new:
                self.map += new
                self.revision += 1

    def map_payload(self, max_points=400_000) -> bytes:
        with self.lock:
            data = bytes(self.map)
        count = len(data) // MAP_POINT.size
        stride = max(1, -(-count // max_points))
        if stride > 1:
            data = b"".join(data[i:i + MAP_POINT.size]
                            for i in range(0, len(data), MAP_POINT.size * stride))
        return struct.pack("<I", len(data) // MAP_POINT.size) + data

    def latest_points(self) -> list:
        """The newest scan as (x, y, z, intensity) tuples, map frame."""
        with self.lock:
            data = self.latest
        return list(MAP_POINT.iter_unpack(data))

    def scan_payload(self) -> bytes:
        with self.lock:
            data = self.latest
        return struct.pack("<I", len(data) // MAP_POINT.size) + data

    def route_payload(self) -> bytes:
        with self.lock:
            data = bytes(self.route)
        return struct.pack("<I", len(data) // 12) + data

    def pose_status(self, now=None) -> dict:
        """Current pose for the frequently polled map view."""
        now = time.time() if now is None else now
        with self.lock:
            last, pose = (self.odom_times[-1] if self.odom_times else None), self.pose
        result = {"odom_age_s": round(now - last, 2) if last is not None else None,
                  "pose": pose.to_dict() if pose else None}
        if pose and self.camera:
            result["camera"] = pose.compose(self.camera).to_dict()
        return result

    def status(self, now=None) -> dict:
        now = time.time() if now is None else now
        with self.lock:
            times = list(self.odom_times)
            voxels, dropped, scans = len(self.voxels), self.dropped, self.scans
            revision, collecting = self.revision, self.collecting
            pending = len(self.pending)
        recent = [t for t in times if now - t <= 2]
        rate = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 and \
            recent[-1] > recent[0] else 0.0
        return {"odom_hz": round(rate, 2), "map_voxels": voxels, "map_dropped": dropped,
                "map_pending": pending, "map_revision": revision, "map_collecting": collecting,
                "scans": scans, "odom_publishers": self.publishers, **self.pose_status(now)}


def alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def stop_group(pgid: int, timeout=30.0, leader: subprocess.Popen | None = None):
    """SIGINT a process group, then SIGKILL it if it outlives the timeout.

    Pass the leader when it is this process's child: until it is reaped it stays a
    zombie, and a zombie still counts as a member of the group.
    """
    try:
        os.killpg(pgid, signal.SIGINT)
    except ProcessLookupError:
        return
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if leader is not None:
            leader.poll()
        try:
            os.killpg(pgid, 0)
        except ProcessLookupError:
            return
        time.sleep(0.2)
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def reap_orphans(root: Path | None = None, proc=Path("/proc"), timeout=30.0) -> list:
    """Stop GLIM processes left by consoles that exited without their cleanup.

    Only folders with an owner file whose process no longer exists are touched;
    a folder of a running console is left alone. Returns the stopped PIDs.
    """
    root = Path(tempfile.gettempdir()) if root is None else root
    stopped = []
    for folder in sorted(root.glob(LIVE_PREFIX + "*")):
        try:
            owner = int((folder / OWNER_FILE).read_text())
        except (OSError, ValueError):
            continue
        if alive(owner):
            continue
        marker = str(folder).encode()
        groups = set()
        for entry in proc.glob("[0-9]*"):
            try:
                if marker in (entry / "cmdline").read_bytes():
                    groups.add(os.getpgid(int(entry.name)))
                    stopped.append(int(entry.name))
            except (OSError, ValueError):
                continue
        for group in groups:
            stop_group(group, timeout)
        shutil.rmtree(folder, ignore_errors=True)
    return sorted(stopped)


class GlimProcess:
    """glim_rosnode in a temporary folder, with its log kept for diagnosis.

    restart() replaces it with a fresh GLIM, so a new scan starts a new SLAM session
    instead of continuing the drift of earlier ones. `command` is for tests.
    """

    def __init__(self, command=None):
        self.command = command
        self.lock = threading.Lock()
        self.restarts = 0
        self.reaped = reap_orphans()
        self._launch()

    def _launch(self):
        from .glim import write_glim_config
        self.folder = Path(tempfile.mkdtemp(prefix=LIVE_PREFIX))
        (self.folder / OWNER_FILE).write_text(str(os.getpid()))
        write_glim_config(self.folder / "config", points_topic=GLIM_POINTS_TOPIC, publish=True)
        self.log = (self.folder / "glim.log").open("wb")
        self.process = subprocess.Popen(
            self.command or ["ros2", "run", "glim_ros", "glim_rosnode", "--ros-args",
                             "-p", f"config_path:={self.folder / 'config'}",
                             "-p", f"dump_path:={self.folder / 'dump'}"],
            stdout=self.log, stderr=subprocess.STDOUT, env=dict(os.environ),
            start_new_session=True)

    def running(self) -> bool:
        return self.process.poll() is None

    def _stop(self):
        # ros2 run exits before glim_rosnode, so wait on the whole process group.
        stop_group(self.process.pid, leader=self.process)
        self.process.wait()
        self.log.close()
        shutil.rmtree(self.folder, ignore_errors=True)

    def stop(self):
        with self.lock:
            self._stop()

    def restart(self):
        with self.lock:
            self._stop()
            self._launch()
            self.restarts += 1
