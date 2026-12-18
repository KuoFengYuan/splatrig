# SPDX-License-Identifier: MIT
"""LiDAR depth maps for the dataset images, for depth-supervised 3DGS training.

Each image's depth comes from the session's LiDAR map, not from a monocular
network. The map points (`points.ply`, world frame) are carried into the image's
OpenCV camera frame. Each point is drawn as a disc as wide as its voxel into a
z-buffer, and the nearest wins. Pixels with no return stay 0, which trainers read
as no data (LichtFeld ignores a target of 0).

The z-buffer is drawn at 1/`scale` of the image size and enlarged by repetition,
so every map has exactly the image's size. Format: `depths/<image name>`, a 16-bit
grayscale PNG of depth along the optical axis (z) in millimetres, up to 65.535 m.

Limits: the map is voxelized, so depth is a surface estimate at voxel size, and a
gap between foreground discs can show a farther surface. Points the dataset left
out (near the sensor, outside the trajectory) give no depth.
"""

from __future__ import annotations

import atexit
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import zlib

from .geometry import Pose

MAX_MM = 65535


def png16_bytes(width: int, height: int, rows) -> bytes:
    """16-bit grayscale PNG from integer rows or packed big-endian rows, unfiltered."""
    def chunk(kind, payload):
        return (struct.pack(">I", len(payload)) + kind + payload +
                struct.pack(">I", zlib.crc32(kind + payload) & 0xffffffff))
    pack = struct.Struct(f">{width}H").pack
    raw = b"".join(b"\0" + (row if isinstance(row, bytes) else pack(*row)) for row in rows)
    if len(raw) != height * (1 + 2 * width):
        raise ValueError("PNG row dimensions do not match the image size")
    return (b"\x89PNG\r\n\x1a\n" +
            chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 16, 0, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def read_png16(data: bytes):
    """(width, height, rows) of a PNG written by png16_bytes (filter 0 only)."""
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("Not a PNG")
    width, height, depth, kind = struct.unpack(">IIBB", data[16:26])
    if (depth, kind) != (16, 0):
        raise ValueError("Expected a 16-bit grayscale PNG")
    position, payload = 8, b""
    while position < len(data):
        length = struct.unpack(">I", data[position:position + 4])[0]
        name = data[position + 4:position + 8]
        if name == b"IDAT":
            payload += data[position + 8:position + 8 + length]
        position += 12 + length
    raw = zlib.decompress(payload)
    stride = 1 + 2 * width
    rows = []
    for v in range(height):
        line = raw[v * stride:(v + 1) * stride]
        if line[0] != 0:
            raise ValueError("Only unfiltered rows are supported")
        rows.append(list(struct.unpack(f">{width}H", line[1:])))
    return width, height, rows


def rotation_matrix(q):
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def render_depth(points, T_world_camera: Pose, size, params, *, scale=4, voxel_m=0.03,
                 near_m=0.3, far_m=40.0, max_radius_px=6.0):
    """Z-buffer of depth (m) at size/scale; 0.0 where nothing was drawn."""
    width, height = size
    w, h = -(-width // scale), -(-height // scale)
    fx, fy, cx, cy = (v / scale for v in params)
    camera_world = T_world_camera.inverse()
    (r00, r01, r02), (r10, r11, r12), (r20, r21, r22) = \
        rotation_matrix(camera_world.quaternion_wxyz)
    t0, t1, t2 = camera_world.translation
    inf = math.inf
    depth = [inf] * (w * h)
    half = 0.5 * voxel_m * fx
    for point in points:
        x, y, z = point[0], point[1], point[2]
        zc = r20 * x + r21 * y + r22 * z + t2
        if zc <= near_m or zc > far_m:
            continue
        u = fx * (r00 * x + r01 * y + r02 * z + t0) / zc + cx
        v = fy * (r10 * x + r11 * y + r12 * z + t1) / zc + cy
        radius = min(max_radius_px, max(0.5, half / zc))
        if u < -radius or v < -radius or u >= w + radius or v >= h + radius:
            continue
        u0, u1 = max(0, int(u - radius)), min(w - 1, int(u + radius))
        v0, v1 = max(0, int(v - radius)), min(h - 1, int(v + radius))
        for row in range(v0 * w, v1 * w + 1, w):
            for index in range(row + u0, row + u1 + 1):
                if zc < depth[index]:
                    depth[index] = zc
    return w, h, [0.0 if d == inf else d for d in depth]


def depth_png(width, height, low_w, depth, scale) -> bytes:
    """Enlarge a low-resolution depth list to width x height, millimetres."""
    rows = []
    for v in range(height):
        start = (v // scale) * low_w
        line = depth[start:start + low_w]
        row = []
        for d in line:
            mm = min(MAX_MM, round(d * 1000.0))
            row.extend([mm] * scale)
        rows.append(row[:width])
    return png16_bytes(width, height, rows)


def read_points(path: Path):
    """(x, y, z) of an ASCII PLY written by export.write_ply."""
    with path.open(encoding="ascii") as stream:
        count = None
        for line in stream:
            if line.startswith("element vertex "):
                count = int(line.split()[2])
            if line.strip() == "end_header":
                break
        if count is None:
            raise ValueError(f"{path} has no vertex element")
        points = []
        for _ in range(count):
            x, y, z = stream.readline().split()[:3]
            points.append((float(x), float(y), float(z)))
    return points


def read_cameras(path: Path) -> dict:
    """camera id -> ((width, height), (fx, fy, cx, cy)) from a COLMAP cameras.txt."""
    cameras = {}
    for line in path.read_text(encoding="ascii").splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        parts = line.split()
        if parts[1] != "PINHOLE":
            raise ValueError("Depth maps need PINHOLE cameras")
        cameras[int(parts[0])] = ((int(parts[2]), int(parts[3])),
                                  tuple(float(v) for v in parts[4:8]))
    return cameras


def write_depth_maps(dataset: Path, *, voxel_m=None, scale=4, progress=None) -> dict:
    """depths/<image name> for every image of an exported dataset folder."""
    report = json.loads((dataset / "report.json").read_text(encoding="utf-8"))
    voxel_m = voxel_m or report.get("voxel_size_m") or 0.03
    cameras = read_cameras(dataset / "sparse/0/cameras.txt")
    points = read_points(dataset / "points.ply")
    records = [json.loads(line) for line in
               (dataset / "image-poses.jsonl").read_text(encoding="utf-8").splitlines()
               if line.strip()]
    folder = dataset / "depths"
    folder.mkdir()
    covered = []
    for number, record in enumerate(records, 1):
        size, params = cameras[record["camera_id"]]
        low_w, _, depth = render_depth(points, Pose.from_dict(record["T_world_camera"]),
                                       size, params, scale=scale, voxel_m=voxel_m)
        (folder / Path(record["image_path"]).name).write_bytes(
            depth_png(size[0], size[1], low_w, depth, scale))
        covered.append(sum(1 for d in depth if d > 0) / len(depth))
        if progress:
            progress(number, len(records))
    covered.sort()
    return {"depth_maps": len(records), "source": "LiDAR map points.ply, z-buffered discs",
            "format": "16-bit PNG, z depth in millimetres, 0 = no data",
            "voxel_m": voxel_m, "render_scale": scale,
            "covered_fraction": {"median": round(covered[len(covered) // 2], 3),
                                 "min": round(covered[0], 3)} if covered else None}


def _mesh_worker(arguments, progress=None):
    """Use the optional geometry interpreter without importing it into the core."""
    python = os.environ.get("SPLATRIG_MESH_PYTHON") or sys.executable
    env = dict(os.environ, PYTHONPATH=str(Path(__file__).resolve().parents[1]))
    command = [python, "-m", "splatrig.meshdepth", *map(str, arguments)]
    cause = ""
    with subprocess.Popen(command, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, errors="replace") as process:
        atexit.register(process.terminate)
        try:
            for line in process.stdout:
                if line.startswith("mesh-view "):
                    if progress:
                        _, current, total = line.split()
                        progress(int(current), int(total))
                elif line.strip():
                    cause = line.strip()
        except BaseException:
            process.terminate()
            raise
        finally:
            atexit.unregister(process.terminate)
    if process.returncode:
        cause = cause or f"worker exited with code {process.returncode}"
        if "ImportError" in cause or "ModuleNotFoundError" in cause:
            cause += " (install splatrig[mesh] or set SPLATRIG_MESH_PYTHON)"
        raise ValueError(f"Cannot build mesh: {cause}")


def scan_session(dataset):
    """Only associate a binary session in the standard process-capture layout."""
    session = dataset.parent / "session"
    if (dataset.name == "dataset" and (dataset.parent / "process.json").is_file()
            and (session / "points.bin").is_file()):
        return session
    return None


def session_dataset(session):
    """The photos of a session in the standard process-capture layout."""
    dataset = session.parent / "dataset"
    if (session.name == "session" and (session.parent / "process.json").is_file()
            and (dataset / "image-poses.jsonl").is_file()):
        return dataset
    return None


def build_surface(session: Path, output: Path, *, voxel=0.03, poisson_depth=0, optimize=False,
                  dataset=None, colors=True):
    """Reconstruct a standalone surface, including sessions without cameras. Vertices
    take their colour from the session's dataset photos when there are any."""
    from .export import new_output
    if dataset is not None and not colors:
        raise ValueError("A dataset is only used for vertex colours")
    if colors and dataset is None:
        dataset = session_dataset(session)
    if dataset is not None and not (dataset / "image-poses.jsonl").is_file():
        raise ValueError(f"{dataset} is not a SplatRig dataset folder")
    if not math.isfinite(voxel) or voxel <= 0:
        raise ValueError("Expected a positive voxel size")
    if type(poisson_depth) is not int or (poisson_depth and not 5 <= poisson_depth <= 12):
        raise ValueError("Poisson depth must be 0 (auto) or 5 to 12")
    with new_output(output, session) as work:
        arguments = ["--surface", session, work, voxel, poisson_depth]
        if optimize:
            arguments.append("--optimize")
        if dataset is not None:
            arguments += ["--colors", dataset.resolve()]
        _mesh_worker(arguments)
        report = json.loads((work / "surface-report.json").read_text(encoding="utf-8"))
    return {**report, "output": str(output.resolve())}


def write_mesh_depth(dataset: Path, output: Path, *, poisson_depth=0, progress=None,
                     session=None) -> dict:
    """Build depth in an unpublished folder. Keep the geometry libraries out of ROS."""
    if type(poisson_depth) is not int or (poisson_depth and not 5 <= poisson_depth <= 12):
        raise ValueError("Poisson depth must be 0 (auto) or 5 to 12")
    for name in ("depths", "depth-confidence", "surface.ply", "depth-report.json"):
        if (output / name).exists():
            raise ValueError(f"{output} already contains {name}")
    arguments = [dataset, output, poisson_depth]
    if session is None:
        session = scan_session(dataset)
    if session is not None:
        arguments.append(session)
    _mesh_worker(arguments, progress)
    result = json.loads((output / "depth-report.json").read_text(encoding="utf-8"))
    result.pop("views")
    return result


def add_depth(dataset: Path, output: Path, *, scale=4, mesh=False, poisson_depth=0,
              session=None) -> dict:
    """A new dataset folder: the given one (files hard-linked where possible) plus
    depths/. The source dataset is not modified; the output appears only on success."""
    import shutil
    from .export import new_output
    dataset = dataset.resolve()
    if not (dataset / "sparse/0/cameras.txt").is_file() or not (dataset / "points.ply").is_file():
        raise ValueError(f"{dataset} is not a SplatRig dataset folder")
    if (dataset / "depths").exists():
        raise ValueError(f"{dataset} already has depths/")
    if poisson_depth and not mesh:
        raise ValueError("--poisson-depth needs --mesh-depth")
    if session is not None and not mesh:
        raise ValueError("--session needs --mesh-depth")
    if mesh and session is None:
        session = scan_session(dataset)
    with new_output(output, dataset) as root:
        for path in sorted(dataset.rglob("*")):
            target = root / path.relative_to(dataset)
            if path.is_dir():
                target.mkdir(parents=True, exist_ok=True)
                continue
            try:
                os.link(path, target)
            except OSError:
                shutil.copy2(path, target)
        report = (write_mesh_depth(root, root, poisson_depth=poisson_depth, session=session) if mesh
                  else write_depth_maps(root, scale=scale))
    return {**report, "dataset": str(output.resolve()), "source_dataset": str(dataset)}
