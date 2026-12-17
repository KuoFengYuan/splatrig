# SPDX-License-Identifier: MIT
"""Check independent LiDAR landmarks against measured pixel locations in exported views."""

from __future__ import annotations

import csv
import math
from pathlib import Path
from statistics import mean, median

from .depthmaps import read_cameras
from .export import new_output
from .geometry import Pose, vector
from .session import read_json, read_jsonl, write_json


def dataset_views(dataset: Path):
    """Named PINHOLE views of one map revision, in the final exported pose frame."""
    report = read_json(dataset / "report.json")
    cameras = read_cameras(dataset / "sparse/0/cameras.txt")
    views = {}
    for record in read_jsonl(dataset / "image-poses.jsonl"):
        name = Path(record["image_path"]).name
        if not name or record["image_path"] != f"images/{name}" or name in views:
            raise ValueError("Expected distinct exported image names in images/")
        if record.get("pose_revision") != report.get("pose_revision"):
            raise ValueError(f"{name} and the LiDAR map have different pose revisions")
        camera = record["camera_id"]
        size, params = cameras[camera]
        fx, fy, cx, cy = vector(params, 4)
        if min(size) <= 0 or min(fx, fy) <= 0:
            raise ValueError(f"Invalid camera for {name}")
        views[name] = (camera, Pose.from_dict(record["T_world_camera"]), size, (fx, fy, cx, cy))
    if not views:
        raise ValueError("The dataset has no camera poses")
    return report, views


def provenance(report):
    return {"pose_revision": report.get("pose_revision"),
            "provisional": report.get("provisional", True),
            "synthetic": report.get("synthetic", False),
            "clock_status": (report.get("clock") or {}).get("status")}


def errors(rows):
    distances = [r["error_px"] for r in rows]
    return {"points": len(rows), "mean_px": mean(distances), "median_px": median(distances),
            "rmse_px": math.sqrt(mean(d*d for d in distances)), "max_px": max(distances),
            "bias_u_px": mean(r["du_px"] for r in rows),
            "bias_v_px": mean(r["dv_px"] for r in rows)}


def check_alignment(dataset: Path, landmarks: Path, output: Path) -> dict:
    """Project world coordinates onto the original pixel grid. Never fit to the checks."""
    report, views = dataset_views(dataset)
    rows, cameras = [], {}
    with landmarks.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        fields = ("x_m", "y_m", "z_m", "u_px", "v_px")
        if not {"image", *fields}.issubset(reader.fieldnames or []):
            raise ValueError("Expected image,x_m,y_m,z_m,u_px,v_px in the landmarks CSV")
        for row in reader:
            name = row["image"]
            if name not in views:
                raise ValueError(f"Unknown image at line {reader.line_num}: {name}")
            camera, pose, (w, h), (fx, fy, cx, cy) = views[name]
            x, y, z, u, v = vector([row[k] for k in fields], 5)
            if not (0 <= u < w and 0 <= v < h):
                raise ValueError(f"Observed pixel outside {name} at line {reader.line_num}")
            a, b, c = pose.inverse().transform((x, y, z))
            if c <= 0:
                raise ValueError(f"Landmark behind {name} at line {reader.line_num}")
            du, dv = fx * a / c + cx - u, fy * b / c + cy - v
            result = {"image": name, "camera": camera, "u_px": u, "v_px": v,
                      "du_px": du, "dv_px": dv, "error_px": math.hypot(du, dv)}
            rows.append(result)
            cameras.setdefault(str(camera), []).append(result)
    if not rows:
        raise ValueError("No landmark observations")
    summary = {**provenance(report), **errors(rows),
               "cameras": {key: errors(parts) for key, parts in cameras.items()},
               "residual": "projected minus observed in original pixels, top left centre (0.5, 0.5)"}
    with new_output(output, dataset) as root:
        write_json(root / "alignment.json", summary)
        with (root / "residuals.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    return {**summary, "output": str(output.resolve())}
