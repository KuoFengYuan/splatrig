# SPDX-License-Identifier: MIT
"""Disjoint groups of views for training and evaluation in a fixed SplatRig map."""

from __future__ import annotations

from array import array
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import sys
import zlib

from .depthmaps import read_png16
from .session import local_file, png_size


def metric_tiff(source, destination):
    """Convert SplatRig millimetres to IEEE float metres for the metric loss."""
    try:
        from PIL import Image
    except ImportError:
        # Single-strip little-endian TIFF for the dependency-free point-depth path.
        try:
            w, h, rows = read_png16(source.read_bytes())
        except (struct.error, zlib.error, IndexError) as exc:
            raise ValueError(f"Unreadable depth map {source.name}") from exc
        pixels = array("f", (mm / 1000 for row in rows for mm in row))
        if sys.byteorder != "little":
            pixels.byteswap()
        tags = [(256, 4, w), (257, 4, h), (258, 3, 32), (259, 3, 1), (262, 3, 1),
                (273, 4, 8 + 2 + 10 * 12 + 4), (277, 3, 1), (278, 4, h),
                (279, 4, 4 * w * h), (339, 3, 3)]
        with destination.open("xb") as stream:
            stream.write(struct.pack("<2sHIH", b"II", 42, 8, len(tags)))
            for tag, kind, value in tags:
                stream.write(struct.pack("<HHII", tag, kind, 1, value))
            stream.write(struct.pack("<I", 0))
            pixels.tofile(stream)
        return any(pixels)
    with Image.open(source) as im:
        metres = im.convert("F").point(lambda z: z * .001)
    with destination.open("xb") as stream:
        metres.save(stream, format="TIFF")
    return metres.getbbox() is not None


def image_lines(dataset: Path) -> list[tuple[str, str, str]]:
    """(name, the image's line, its points line) for each image of the sparse model."""
    lines = (dataset / "sparse/0/images.txt").read_text(encoding="utf-8").split("\n")
    found, at = [], 0
    while at < len(lines):
        line = lines[at]
        if line.startswith("#") or not line.strip():
            at += 1
            continue
        fields = line.split(" ", 9)
        if len(fields) < 10:
            raise ValueError(f"images.txt line {at + 1} is not an image")
        found.append((fields[9].strip(), line, lines[at + 1] if at + 1 < len(lines) else ""))
        at += 2
    return found


def photo_records(dataset: Path) -> list[dict]:
    """The dataset's photos in name order, the order the trainer counts them in: image,
    camera, and the lens name and frame number when the dataset recorded them."""
    records = {name: {"image": name, "camera": int(line.split(" ", 9)[8]), "lens": None,
                      "frame": None} for name, line, _ in image_lines(dataset)}
    poses = dataset / "image-poses.jsonl"
    if poses.is_file():
        with poses.open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    pose = json.loads(line)
                    record = records.get(str(pose["image_path"]).removeprefix("images/"))
                except (ValueError, KeyError, TypeError):
                    continue
                if record is None:
                    continue
                frame = pose.get("capture_id")
                if isinstance(frame, int) and not isinstance(frame, bool):
                    record["frame"] = frame
                lens = Path(str(pose.get("source_image_path", ""))).parent.name
                if lens and lens != "images":
                    record["lens"] = lens
    return [records[name] for name in sorted(records)]


def holdout_plan(dataset: Path, records: list[dict], every: int) -> dict:
    """Reserve complete captures, independent of lens count and registration gaps."""
    if type(every) is not int or not 2 <= every <= 1000:
        raise ValueError("Hold out every Nth capture with N from 2 to 1000")
    if any(r["frame"] is None or r["frame"] <= 0 for r in records):
        raise ValueError("Holding out captures needs a positive capture_id for every photo")
    positions = sorted({r["frame"] for r in records})
    if len(positions) < every:
        raise ValueError(f"Cannot hold out every {every} captures with {len(positions)} positions")
    reserved = set(positions[every - 1::every])
    names = [r["image"] for r in records if r["frame"] in reserved]
    digest = hashlib.sha256()
    for name in ("sparse/0/images.txt", "sparse/0/cameras.txt", "image-poses.jsonl"):
        digest.update((dataset / name).read_bytes())
    return {"every": every, "positions": len(positions), "held_out_ids": sorted(reserved),
            "held_out_images": names, "training_images": len(records) - len(names),
            "model_sha256": digest.hexdigest()}


def subset_dataset(dataset: Path, folder: Path, names: set[str], *, training=False,
                   depths: Path | None = None):
    """Link selected views only. Export text alone so no original binary can take precedence."""
    sparse = folder / "sparse/0"
    sparse.mkdir(parents=True)
    shutil.copyfile(dataset / "sparse/0/cameras.txt", sparse / "cameras.txt")
    kept = ["# Image list with two lines of data per image"]
    for name, line, _ in image_lines(dataset):
        if name in names:
            if Path(name).name != name or name in ("", ".", ".."):
                raise ValueError(f"Expected a flat exported image name: {name}")
            kept += [line, ""]
    if not names or len(kept) != 1 + 2 * len(names):
        raise ValueError("Missing or duplicate photos in subset")
    (sparse / "images.txt").write_text("\n".join(kept) + "\n", encoding="utf-8")
    if training:
        # SplatRig's seed points have no image tracks. Do not carry references to
        # held-out views when given a model with tracks from another exporter.
        with (dataset / "sparse/0/points3D.txt").open(encoding="ascii") as source, (
                sparse / "points3D.txt").open("x", encoding="ascii") as target:
            for line in source:
                if line.strip() and not line.startswith("#"):
                    target.write(" ".join(line.split(maxsplit=8)[:8]).rstrip() + "\n")
    else:
        (sparse / "points3D.txt").write_text("# 3D point list\n", encoding="utf-8")
    parts = {"images": dataset / "images"}
    if (dataset / "masks").is_dir():
        parts["masks"] = dataset / "masks"
    if depths is not None:
        parts["depths"] = depths
    nonempty = 0
    for part, root in parts.items():
        (folder / part).mkdir()
        for name in names:
            if not training and part == "masks" and not (root / name).is_file():
                continue  # evaluation also accepts partially masked older datasets
            source = local_file(root, name)
            if part == "depths":
                with source.open("rb") as stream:
                    header = stream.read(26)
                if header[24:26] != b"\x10\x00" or png_size(source) != png_size(
                        dataset / "images" / name):
                    raise ValueError(f"Expected a matching 16-bit grayscale depth map for {name}")
                destination = folder / part / Path(name).with_suffix(".tif")
                nonempty += metric_tiff(source, destination)
            else:
                os.symlink(os.path.relpath(source, folder / part), folder / part / name)
    if depths is not None and not nonempty:
        raise ValueError("No supported depth in the training views")
