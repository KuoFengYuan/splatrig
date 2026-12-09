# SPDX-License-Identifier: MIT
"""GoPro MAX2 .360 recordings to equirectangular panoramas and pinhole views, with
media timestamps.

Each .360 file carries two HEVC tracks of 5888x1920. Track 0 holds the LEFT,
FRONT and RIGHT equi-angular cube faces and track 1 holds DOWN, BACK and TOP
(rotated 90 degrees). LEFT, RIGHT, DOWN and TOP are 1984 px wide: two lens
halves of 992 px that overlap by 64 px around the face midline. Removing the
64 px at the midline gives 1920 px faces; stacking the tracks gives the YouTube
EAC layout that ffmpeg's v360 filter reads. Layout per max2sphere's MAX2
template {5888, 1920, 1984, 1920, 32, 7680}; orientation was checked visually.

v360 expects the layout video sites use, where each row of faces carries 2 px of
border on its outer sides and the faces fill what is left. The camera's faces have
no border: pixels either side of a face edge continue each other. Read as they
are, every face comes out 0.2 % too small across the rows and what a view shows
jumps by 4 face pixels where it crosses from a face of one row to a face of the
other. `faces_graph` therefore adds the border v360 expects, filled from the
nearest pixel, and `probe_faces` measures that the installed ffmpeg reads the
result where this module's model says.

The hard cut at the lens midline shows stitching parallax for near objects: each
half is seen from its own lens, and the lenses sit a few centimetres apart. The
recording states that distance (see `lens_baseline_m`).
Timestamps are media time in the camera clock (first video frame = 0); they are
not wall-clock or LiDAR time until a clock model maps them.
"""

from __future__ import annotations

from fractions import Fraction
import json
import math
from pathlib import Path
import re
import subprocess

from .export import new_output
from .panorama import View, probe_report, resampling_error, run_tool
from .session import write_json, write_jsonl

TRACK = (5888, 1920)
FACE = 1920
HALF = 960
OVERLAP = 64
# Border v360 expects on the outer sides of each row of faces, in pixels of every
# plane: chroma is brought to full resolution first so that it gets the same.
BORDER = 2


# Plausible distances between the two lens centres; anything else is not believed.
BASELINE_RANGE_M = (0.01, 0.08)


def lens_baseline_m(path: Path) -> float | None:
    """Distance between the two lens centres from the recording's factory calibration.

    GPMF SHFZ is the second lens's position along the first lens's axis, in mm
    (-34.2 on the MAX2 this was written with; COLMAP, left free to place the back
    views, put them 33.5 to 34.7 mm behind the front ones). None when the file
    does not say or the value is implausible.
    """
    from .gpmf import settings
    try:
        shift = settings(path).get("SHFZ")
    except OSError:
        return None
    if isinstance(shift, bool) or not isinstance(shift, (int, float)):
        return None
    baseline = abs(shift) / 1000
    return round(baseline, 5) if BASELINE_RANGE_M[0] <= baseline <= BASELINE_RANGE_M[1] else None


def exposure_times_s(path: Path, frames: int, ffmpeg="ffmpeg", ffprobe="ffprobe"):
    """Exposure time of every video frame in seconds (GPMF SHUT), or None when the
    recording does not carry exactly one plausible value per frame."""
    from .gpmf import read_stream
    try:
        metadata = probe(path, ffprobe)["metadata"]
        values = read_stream(path, metadata[0], "SHUT", ffmpeg) if metadata else []
    except ValueError:
        return None
    if len(values) != frames or not all(
            isinstance(v, float) and 1e-6 < v < 1.0 for v in values):
        return None
    return values


def select_expression(frames) -> str:
    """ffmpeg select expression (commas escaped for a filter graph) for frame indices."""
    return "+".join(f"eq(n\\,{index})" for index in frames)


def full_chroma(pix_fmt: str) -> str:
    """The pixel format with the same range and depth and chroma at full resolution."""
    full = re.sub(r"4(20|22|44)", "444", pix_fmt, count=1)
    if "444" not in full:
        raise ValueError(f"Unexpected MAX2 pixel format: {pix_fmt}")
    return full


def faces_graph(pix_fmt: str, select: str | None = None) -> str:
    """ffmpeg filter graph: two MAX2 tracks -> [eac], the faces as v360's EAC input.

    `select` picks frames by index on each track before any crop or projection, so
    unselected frames are only decoded. pix_fmt is the tracks' pixel format.
    """
    pick = f"select='{select}'," if select else ""
    border = (f"format={full_chroma(pix_fmt)},"
              f"pad={3 * FACE + 2 * BORDER}:{FACE + 2 * BORDER}:{BORDER}:{BORDER},"
              f"fillborders={BORDER}:{BORDER}:{BORDER}:{BORDER}:smear")

    def row(stream, tag):
        left = f"[{tag}0]crop={HALF}:{FACE}:0:0[{tag}l0];[{tag}1]crop={HALF}:{FACE}:{HALF + OVERLAP}:0[{tag}l1]"
        center = f"[{tag}2]crop={FACE}:{FACE}:{FACE + OVERLAP}:0[{tag}c]"
        right_x = 2 * FACE + OVERLAP
        right = (f"[{tag}3]crop={HALF}:{FACE}:{right_x}:0[{tag}r0];"
                 f"[{tag}4]crop={HALF}:{FACE}:{right_x + HALF + OVERLAP}:0[{tag}r1]")
        return (f"[0:v:{stream}]{pick}split=5[{tag}0][{tag}1][{tag}2][{tag}3][{tag}4];{left};"
                f"{center};{right};[{tag}l0][{tag}l1]hstack[{tag}L];[{tag}r0][{tag}r1]hstack[{tag}R];"
                f"[{tag}L][{tag}c][{tag}R]hstack=3,{border}[{tag}row]")
    return f"{row(0, 'a')};{row(1, 'b')};[arow][brow]vstack[eac]"


def eac_graph(width: int, pix_fmt: str, select: str | None = None) -> str:
    """ffmpeg filter graph: two MAX2 tracks -> equirectangular of width x width/2
    (the caller names the output)."""
    return (f"{faces_graph(pix_fmt, select)};"
            f"[eac]v360=input=eac:output=e:w={width}:h={width // 2}")


def probe_faces(ffmpeg="ffmpeg") -> dict:
    """Measure where the installed v360 reads the front face of a bordered layout.

    The front face of a small layout encodes its own ray directions; a view inside
    it is compared with the equi-angular model. A reader that expects another
    border, or none, is off by pixels here and is refused.
    """
    face = 128
    width, height = 3 * face + 2 * BORDER, 2 * (face + 2 * BORDER)

    def rays():
        for v in range(height):
            for u in range(width):
                # Face coordinates of the pixel centre, held at the front face's edge
                # pixels outside it (the border repeats them; other faces are not read).
                a = min(max(u - BORDER - face, 0), face - 1) + 0.5
                b = min(max(v - BORDER, 0), face - 1) + 0.5
                x = math.tan((a / face - 0.5) * math.pi / 2)
                y = math.tan((b / face - 0.5) * math.pi / 2)
                norm = math.sqrt(x * x + y * y + 1)
                yield (x / norm, y / norm, 1 / norm)

    limit = math.tan((0.5 - 3 / face) * math.pi / 2)  # three pixels inside the face
    inside = lambda ray: ray[2] > 0 and max(abs(ray[0]), abs(ray[1])) < limit * ray[2]
    worst, bias = resampling_error(ffmpeg, rays(), width, height, "input=eac",
                                   math.pi / 2 / face, View("probe", 9, -7, 11),
                                   fov_deg=60.0, inside=inside)
    return probe_report(ffmpeg, worst, bias, width, "cube faces")


def probe(path: Path, ffprobe="ffprobe") -> dict:
    data = json.loads(run_tool([ffprobe, "-v", "error", "-show_entries",
                                "stream=index,codec_type,width,height,pix_fmt,time_base,"
                                "r_frame_rate:stream_tags=handler_name", "-of", "json",
                                str(path)]))
    video = [s for s in data.get("streams", []) if s.get("codec_type") == "video"]
    if len(video) < 2 or any((s.get("width"), s.get("height")) != TRACK for s in video[:2]):
        raise ValueError(f"{path.name}: expected two {TRACK[0]}x{TRACK[1]} MAX2 video tracks")
    if not video[0].get("pix_fmt") or video[0].get("pix_fmt") != video[1].get("pix_fmt"):
        raise ValueError(f"{path.name}: the two video tracks differ in pixel format")
    return {"video": video[:2], "metadata": [s["index"] for s in data["streams"]
                                              if s.get("tags", {}).get("handler_name") == "GoPro MET"]}


def frame_times_ns(path: Path, stream_index: int, time_base: str, ffprobe="ffprobe") -> list[int]:
    """Presentation times of every frame of one video track, ns from the first frame."""
    output = run_tool([ffprobe, "-v", "error", "-select_streams", str(stream_index),
                       "-show_entries", "packet=pts", "-of", "csv=p=0", str(path)]).decode()
    pts = sorted(int(value) for value in re.findall(r"-?\d+", output))
    if not pts:
        raise ValueError(f"{path.name}: no video packets")
    base = Fraction(time_base)
    return [round((value - pts[0]) * base * 1_000_000_000) for value in pts]


def extract(path: Path, destination: Path, *, every: int = 15, frames=None, width: int = 3840,
            image_format="jpg", first_id: int = 1, ffmpeg="ffmpeg", ffprobe="ffprobe",
            times: list[int] | None = None) -> dict:
    """Decode every Nth original frame, or the listed frame indices; write panoramas.jsonl."""
    if every < 1 or width < 256 or width % 2 or image_format not in {"jpg", "png"}:
        raise ValueError("Use every >= 1, an even width >= 256 and jpg or png output")
    info = probe(path, ffprobe)
    track = info["video"][0]
    if times is None:
        times = frame_times_ns(path, track["index"], track["time_base"], ffprobe)
    if frames is None:
        selected = list(range(0, len(times), every))
        expression = f"not(mod(n\\,{every}))"
    else:
        selected = sorted(set(frames))
        if not selected or selected[0] < 0 or selected[-1] >= len(times):
            raise ValueError(f"Frame indices must lie in 0..{len(times) - 1}")
        expression = select_expression(selected)
    reader = probe_faces(ffmpeg)
    with new_output(destination, path.parent) as root:
        (root / "images").mkdir()
        pattern = root / "images" / f"panorama_%06d.{image_format}"
        quality = ["-q:v", "2"] if image_format == "jpg" else []
        run_tool([ffmpeg, "-v", "error", "-nostdin", "-i", str(path), "-filter_complex",
                  eac_graph(width, track["pix_fmt"], expression) + "[out]", "-map", "[out]",
                  "-fps_mode", "passthrough", *quality, "-start_number", "1", str(pattern)])
        written = sorted((root / "images").glob(f"panorama_*.{image_format}"))
        if len(written) != len(selected):
            raise ValueError(f"Decoded {len(written)} panoramas, expected {len(selected)}")
        records = [{"id": first_id + index, "timestamp_ns": times[frame],
                    "image_path": f"images/{image.name}", "source_frame": frame}
                   for index, (frame, image) in enumerate(zip(selected, written))]
        write_jsonl(root / "panoramas.jsonl", records)
        report = {"source": str(path.resolve()), "track_frames": len(times),
                  "every_nth_frame": every if frames is None else None,
                  "panoramas": len(records), "width": width,
                  "clock": "camera media time, ns from the first video frame",
                  "metadata_streams": info["metadata"],
                  "lens_baseline_m": lens_baseline_m(path),
                  "face_reader": reader,
                  "limitations": ["hard cut at lens midline: near-object stitching parallax",
                                  "rolling shutter and per-lens exposure not modeled",
                                  "GPMF orientation/stabilization metadata not applied"]}
        write_json(root / "max2-frames.json", report)
    return report


def cut_views(path: Path, images: Path, numbers: dict, views, *, size: int, fov_deg: float,
              interp="lanczos", ffmpeg="ffmpeg", ffprobe="ffprobe") -> None:
    """Pinhole views of chosen frames, resampled once from the cube faces.

    `numbers` maps each original frame index to the number its pictures take; they
    are written as images/<view name>/<number:08d>.png into existing directories.
    One decoding pass serves every view.
    """
    pix_fmt = probe(path, ffprobe)["video"][0]["pix_fmt"]
    order = sorted(numbers)
    if not order or not views:
        raise ValueError("Nothing to cut")
    labels = [f"[e{index}]" for index in range(len(views))]
    graph = (f"{faces_graph(pix_fmt, select_expression(order))};"
             f"[eac]split={len(views)}{''.join(labels)};"
             + ";".join(f"{label}{view.ffmpeg_filter(size, fov_deg, interp, 'input=eac')}[o{index}]"
                        for index, (label, view) in enumerate(zip(labels, views))))
    command = [ffmpeg, "-v", "error", "-nostdin", "-i", str(path), "-filter_complex", graph]
    for index, view in enumerate(views):
        command += ["-map", f"[o{index}]", "-fps_mode", "passthrough", "-pix_fmt", "rgb24",
                    "-start_number", "1", str(images / view.name / "cut-%08d.png")]
    run_tool(command)
    for view in views:
        written = sorted((images / view.name).glob("cut-*.png"))
        if len(written) != len(order):
            raise ValueError(f"Cut {len(written)} {view.name} views, expected {len(order)}")
        for picture, frame in zip(written, order):
            picture.rename(picture.with_name(f"{numbers[frame]:08d}.png"))
