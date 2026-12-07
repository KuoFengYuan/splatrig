# SPDX-License-Identifier: MIT
"""Person masks for a dataset's images, merged into masks/ (0 = ignore).

People in the photos, the operator above all, appear at a different place in
every photo and leave ghosts in Gaussian splatting. A COCO instance segmentation
model (torchvision Mask R-CNN v2, BSD licence, weights downloaded on first use)
finds them in each image; views looking steeply up or down see people rotated,
so those are also run at the other three right-angle turns. The person pixels,
widened by `dilate` pixels, are set to 0 in masks/<image name>, keeping whatever
the mask already ignored (the rig).

The operator holds the rig, so they stay at about the same place in the images
of one view direction, but the detector misses them in some photos. Every pixel
that is a person in at least `operator_share` of a view's photos is therefore
ignored, widened by three times `dilate`, in all photos of that view. On a 23-panorama scan of 2026-12-02 the
detector found nobody in 4 back-left photos whose neighbours had the operator's
arm, and those photos trained the jacket into the scene.

With SAM 2.1 installed in that Python (the `sam2` package from
github.com/facebookresearch/sam2, Apache 2.0; checkpoint downloaded on first use),
a second pass outlines every person precisely: each Mask R-CNN box, and the
operator's usual place in each view (its bounding box and centre), prompt SAM.
That also finds the operator from behind, where Mask R-CNN finds only part of the
shoulder or nothing. A SAM outline of the operator's place is used only when it
overlaps that place and is not much larger, so it cannot take in the scene. The
Mask R-CNN masks are kept as well. Without SAM, the place itself is ignored,
widened by three times `dilate`.

Near the operator's usual place, weaker person detections (from `weak_score`) are
outlined as well: Mask R-CNN scored the operator's shoulder seen from behind at
0.36–0.45. Elsewhere only `score` counts, so a jacket hung on a chair is not
taken for a person more often than before.

The views of a dual-lens panorama stay away from the lens seam, so a person
standing in that direction is cut off at a view's edge: on a phone scan of
2026-12-07 the operator stood at the seam and one view showed only a hand, which
the detector did not take for a person. With `sphere` (the panoramas and each
camera's rotation in the panorama's frame), people are therefore also looked for
in SPHERE_VIEWS, wide views cut from each panorama that cover every direction,
the seam included. What is found there is carried into the dataset's views of
that panorama, which share its centre, and joins the detections above. Only a
person the view shows part of is carried into it, one reaching the image's border:
a person wholly inside a view is left to that view's own, sharper detection. A
carried person must also score `score` and fill SPHERE_MIN_SHARE of the wide view.
On that scan these two limits kept out a figurine, a printed box and a charm on a
desk, which the wide views took for people. Carried people count towards the
operator's usual place like any other: the jacket at the edge of the back view was
found in 8 of 13 photos this way, and its place covered the other five.

This module runs in a separate Python with torch and torchvision, started by the
pipeline as `python -m splatrig.personmask`; the offline core never imports torch.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

TORCH_PYTHON = "SPLATRIG_TORCH_PYTHON"
SAM_CHECKPOINT = "SPLATRIG_SAM2_CHECKPOINT"
SAM_URL = ("https://dl.fbaipublicfiles.com/segment_anything_2/092824/"
           "sam2.1_hiera_base_plus.pt")
SAM_CONFIG = "configs/sam2.1/sam2.1_hiera_b+.yaml"
COARSE = 4  # person masks kept for the second pass at 1/COARSE of the image size
# (yaw, pitch) in degrees of the views people are looked for in on the whole sphere:
# six around looking a little down, where a person holding the rig is, and two
# looking up across the lens seam, which the dataset's upward views leave out.
SPHERE_VIEWS = tuple((yaw, -15.0) for yaw in range(0, 360, 60)) + ((90.0, 35.0), (-90.0, 35.0))
SPHERE_FOV_DEG = 110.0
SPHERE_SIZE = 1024
SPHERE_MIN_SHARE = 0.01  # of a wide view; smaller "people" there are desk objects
BORDER_PX = 8


def view_matrix(yaw_deg: float, pitch_deg: float) -> list:
    """R_sphere_view = Ry(yaw) Rx(pitch), rows as lists (see panorama.View.rotation)."""
    y, p = math.radians(yaw_deg), math.radians(pitch_deg)
    return [[math.cos(y), math.sin(y) * math.sin(p), math.sin(y) * math.cos(p)],
            [0.0, math.cos(p), -math.sin(p)],
            [-math.sin(y), math.cos(y) * math.sin(p), math.cos(y) * math.cos(p)]]


def quaternion_matrix(q) -> list:
    """Rotation matrix of a unit quaternion (wxyz), rows as lists."""
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def run(dataset: Path, python: str | None = None, rotate_cameras=(), score=0.5, dilate=12,
        operator_share=0.25, segmenter="auto", weak_score=0.3, sphere=None,
        command=None) -> dict:
    """Start the helper in `python` (or $SPLATRIG_TORCH_PYTHON) and return its report.

    sphere, if given, lets people be found on the whole panorama: {"root": the folder
    the records' source_panorama_path is relative to, "cameras": {camera id:
    {"q_sphere_camera": wxyz, "params": [fx, fy, cx, cy]}}}.
    """
    python = python or os.environ.get(TORCH_PYTHON)
    if not python and command is None:
        return {"masks": 0, "skipped": f"set {TORCH_PYTHON} to a Python with torch and "
                                       "torchvision to mask people"}
    package = str(Path(__file__).resolve().parent.parent)
    environment = {**os.environ, "PYTHONPATH": package + os.pathsep +
                   os.environ.get("PYTHONPATH", "")}
    argv = (command or [python, "-m", "splatrig.personmask"]) + [
        str(dataset), "--score", str(score), "--weak-score", str(weak_score),
        "--dilate", str(dilate),
        "--operator-share", str(operator_share), "--segmenter", segmenter,
        "--rotate-cameras", ",".join(str(c) for c in rotate_cameras)]
    if sphere:
        argv += ["--sphere", json.dumps(sphere)]
    result = subprocess.run(argv, capture_output=True, text=True, env=environment)
    if result.returncode:
        lines = (result.stderr or result.stdout).strip().splitlines()
        raise ValueError(f"Person masks failed: {lines[-1] if lines else 'no output'}")
    return json.loads(result.stdout.strip().splitlines()[-1])


def main(argv=None) -> int:
    import argparse
    parser = argparse.ArgumentParser(prog="python -m splatrig.personmask")
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--score", type=float, default=0.5)
    parser.add_argument("--weak-score", type=float, default=0.3)
    parser.add_argument("--dilate", type=int, default=12)
    parser.add_argument("--rotate-cameras", default="")
    parser.add_argument("--operator-share", type=float, default=0.25)
    parser.add_argument("--segmenter", choices=("auto", "sam2", "maskrcnn"), default="auto")
    parser.add_argument("--sphere", type=json.loads, default=None)
    args = parser.parse_args(argv)

    import torch
    import torch.nn.functional as F
    from torchvision.io import ImageReadMode, decode_png, read_image, write_png
    from torchvision.models.detection import (MaskRCNN_ResNet50_FPN_V2_Weights,
                                              maskrcnn_resnet50_fpn_v2)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    model = maskrcnn_resnet50_fpn_v2(weights=MaskRCNN_ResNet50_FPN_V2_Weights.DEFAULT)
    model = model.eval().to(device)
    person = MaskRCNN_ResNet50_FPN_V2_Weights.DEFAULT.meta["categories"].index("person")
    rotate = {int(c) for c in args.rotate_cameras.split(",") if c}

    floor = min(args.score, args.weak_score)

    def instances(image):
        """(boolean mask, score) per person found at `floor` or above."""
        with torch.no_grad():
            found = model([image.float() / 255])[0]
        keep = (found["labels"] == person) & (found["scores"] >= floor)
        return [(m > 0.5, float(s)) for m, s in zip(found["masks"][keep, 0],
                                                     found["scores"][keep])]

    def box(mask):
        rows, columns = torch.nonzero(mask.any(1)), torch.nonzero(mask.any(0))
        return [int(columns[0]), int(rows[0]), int(columns[-1]) + 1, int(rows[-1]) + 1]

    def prompt(mask):
        """What the second pass needs of one person: its box and a coarse copy."""
        return {"box": box(mask), "coarse": mask[::COARSE, ::COARSE].cpu()}

    sam, sam_note = None, None
    if args.segmenter != "maskrcnn":
        try:
            sam = load_sam(device)
        except Exception as error:  # reported; Mask R-CNN alone is still used
            if args.segmenter == "sam2":
                raise
            sam_note = f"SAM 2.1 not used: {type(error).__name__}: {error}"

    # People on the whole panorama, carried into the dataset's views of it.
    sphere_note, carried_instances, carried_images = None, 0, 0
    sphere_cache, rays_cache = [None, []], {}

    def cut(panorama, rotation, focal):
        """A SPHERE_SIZE pinhole view of an equirectangular image (OpenCV sphere axes)."""
        c = (torch.arange(SPHERE_SIZE, device=device) + 0.5 - SPHERE_SIZE / 2) / focal
        v, u = torch.meshgrid(c, c, indexing="ij")
        rays = torch.stack([u, v, torch.ones_like(u)], -1) @ rotation.T
        rays = rays / rays.norm(dim=-1, keepdim=True)
        longitude = torch.atan2(rays[..., 0], rays[..., 2])
        latitude = -torch.asin(rays[..., 1].clamp(-1, 1))
        grid = torch.stack([longitude / math.pi, -latitude / (math.pi / 2)], -1)[None]
        return F.grid_sample(panorama[None], grid, mode="bilinear", padding_mode="border",
                             align_corners=False)[0]

    def sphere_people(path):
        """[(R_sphere_view, [(mask, score), ...])] for one panorama; the last one is kept."""
        if sphere_cache[0] != path:
            panorama = read_image(str(path), ImageReadMode.RGB).to(device).float()
            while panorama.shape[2] > 4 * SPHERE_SIZE:  # no finer than the views need
                panorama = F.avg_pool2d(panorama[None], 2)[0]
            focal = SPHERE_SIZE / 2 / math.tan(math.radians(SPHERE_FOV_DEG) / 2)
            found = []
            for yaw, pitch in SPHERE_VIEWS:
                rotation = torch.tensor(view_matrix(yaw, pitch), device=device)
                people_here = [(m, s) for m, s in
                               instances(cut(panorama, rotation, focal).round().clamp(0, 255))
                               if s >= args.score and float(m.float().mean()) >= SPHERE_MIN_SHARE]
                if people_here:
                    found.append((rotation, people_here))
            sphere_cache[:] = [path, found]
        return sphere_cache[1]

    def carried(record, shape):
        """Person instances of the record's panorama, as masks of the record's image."""
        camera = (args.sphere.get("cameras") or {}).get(str(record["camera_id"]))
        source = record.get("source_panorama_path")
        if not camera or not source:
            return []
        found = sphere_people(Path(args.sphere["root"]) / source)
        if not found:
            return []
        key = (record["camera_id"], tuple(shape))
        if key not in rays_cache:
            fx, fy, cx, cy = camera["params"]
            v, u = torch.meshgrid(torch.arange(shape[0], device=device) + 0.5,
                                  torch.arange(shape[1], device=device) + 0.5, indexing="ij")
            rays = torch.stack([(u - cx) / fx, (v - cy) / fy, torch.ones_like(u)], -1)
            rays_cache[key] = rays @ torch.tensor(quaternion_matrix(camera["q_sphere_camera"]),
                                                  device=device).T
        rays, focal = rays_cache[key], SPHERE_SIZE / 2 / math.tan(math.radians(SPHERE_FOV_DEG) / 2)
        result = []
        for rotation, people_here in found:
            local = rays @ rotation  # sphere rays in that view's frame
            ahead = local[..., 2] > 1e-6
            depth = torch.where(ahead, local[..., 2], torch.ones_like(local[..., 2]))
            grid = torch.stack([local[..., 0] / depth, local[..., 1] / depth], -1) * \
                (2 * focal / SPHERE_SIZE)
            inside = ahead & (grid.abs() <= 1).all(-1)
            if not inside.any():
                continue
            for mask, score in people_here:
                seen = F.grid_sample(mask[None, None].float(), grid[None], mode="nearest",
                                     padding_mode="zeros", align_corners=False)[0, 0] > 0.5
                seen &= inside
                # Part of a person: the rest lies beyond this image's border.
                if (seen[:BORDER_PX].any() or seen[-BORDER_PX:].any() or
                        seen[:, :BORDER_PX].any() or seen[:, -BORDER_PX:].any()):
                    result.append((seen, score))
        return result

    started = time.time()
    folder = args.dataset / "masks"
    folder.mkdir(exist_ok=True)
    fractions, records, counts, people, weak = {}, [], {}, {}, {}
    with (args.dataset / "image-poses.jsonl").open(encoding="utf-8") as stream:
        records = [json.loads(line) for line in stream if line.strip()]
    for record in records:
        name = Path(record["image_path"]).name
        image = read_image(str(args.dataset / "images" / name), ImageReadMode.RGB).to(device)
        detected = instances(image)
        if record["camera_id"] in rotate:
            for turns in (1, 2, 3):
                turned = torch.rot90(image, turns, (1, 2))
                detected += [(torch.rot90(m, -turns, (0, 1)), s) for m, s in instances(turned)]
        if args.sphere:
            try:
                extra = carried(record, image.shape[1:])
            except (OSError, RuntimeError) as error:  # a panorama that cannot be read
                extra, sphere_note = [], f"{type(error).__name__}: {error}"
            carried_instances += len(extra)
            carried_images += bool(extra)
            detected += extra  # they also count towards the operator's usual place
        masks = [m for m, s in detected if s >= args.score and m.any()]
        found = torch.zeros(image.shape[1:], dtype=torch.bool, device=device)
        for mask in masks:
            found |= mask
        people[name] = [prompt(m) for m in masks]
        weak[name] = [prompt(m) for m, s in detected if s < args.score and m.any()]
        if args.dilate > 0:
            size = 2 * args.dilate + 1
            found = F.max_pool2d(found[None, None].float(), size, 1, args.dilate)[0, 0] > 0
        target = folder / name
        keep = torch.full(found.shape, 255, dtype=torch.uint8, device=device)
        if target.exists():  # an existing mask (the rig) stays ignored
            keep = decode_png(torch.frombuffer(bytearray(target.read_bytes()), dtype=torch.uint8),
                              ImageReadMode.GRAY)[0].to(device)
        keep[found] = 0
        # Masks of one camera may be hard links to one file; replace, never write through.
        target.unlink(missing_ok=True)
        write_png(keep[None].cpu(), str(target))
        fractions.setdefault(record["camera_id"], []).append(float(found.float().mean()))
        total = counts.get(record["camera_id"])
        counts[record["camera_id"]] = found.short() if total is None else total + found.short()

    # Second pass: the operator's usual place in each view, for photos the detector
    # missed; with SAM, an exact outline of every person as well.
    zones, extended, prompts = {}, 0, {"operator_accepted": 0, "operator_rejected": 0}
    weak_used = 0
    zone_of = {}
    for camera, total in counts.items():
        core = total >= max(2, args.operator_share * len(fractions[camera]))
        zone = core
        if core.any() and sam is None:  # the operator moves a little; widen their place
            size = 6 * args.dilate + 1
            zone = F.max_pool2d(core[None, None].float(), size, 1, 3 * args.dilate)[0, 0] > 0
        zones[str(camera)] = round(float(zone.float().mean()), 4)
        zone_of[camera] = (core, zone)
    for record in records:
        core, zone = zone_of[record["camera_id"]]
        name = Path(record["image_path"]).name
        near = []  # weaker detections lying mostly in the operator's usual place
        if core.any():
            coarse_core = core[::COARSE, ::COARSE].cpu()
            near = [p for p in weak[name]
                    if float((p["coarse"] & coarse_core).sum()) >= 0.3 * float(p["coarse"].sum())]
        weak_used += len(near)
        outlined = people[name] + near
        if not zone.any() and not outlined:
            continue
        target = folder / name
        keep = decode_png(torch.frombuffer(bytearray(target.read_bytes()), dtype=torch.uint8),
                          ImageReadMode.GRAY)[0].to(device)
        add = zone.clone()
        if sam is not None and (outlined or core.any()):  # nothing to outline otherwise
            image = read_image(str(args.dataset / "images" / name), ImageReadMode.RGB)
            outline, accepted = sam_people(sam, image, [p["box"] for p in outlined], core)
            add |= outline.to(device)
            if accepted is not None:
                prompts["operator_accepted" if accepted else "operator_rejected"] += 1
        elif near:  # Mask R-CNN alone: the weaker detections as found
            for p in near:
                add |= F.interpolate(p["coarse"][None, None].float(), size=tuple(add.shape),
                                     mode="nearest")[0, 0].to(device) > 0
        if sam is not None or near:
            if args.dilate > 0:
                size = 2 * args.dilate + 1
                add = F.max_pool2d(add[None, None].float(), size, 1, args.dilate)[0, 0] > 0
        added = add & (keep > 0)
        if added.any():
            keep[added] = 0
            target.unlink()
            write_png(keep[None].cpu(), str(target))
            if float(added.float().mean()) > 0.01:
                extended += 1
    report = {"masks": len(records), "model": "torchvision maskrcnn_resnet50_fpn_v2 (COCO)",
              "device": device, "score": args.score, "dilate_px": args.dilate,
              "rotated_cameras": sorted(rotate), "seconds": round(time.time() - started, 1),
              "operator_share": args.operator_share, "operator_zone_by_camera": zones,
              "images_extended_by_zone": extended, "weak_score": args.weak_score,
              "weak_operator_detections": weak_used,
              "segmenter": "Mask R-CNN boxes refined by SAM 2.1 (hiera base+)" if sam
              else "Mask R-CNN", "sam_note": sam_note,
              "operator_prompts": prompts if sam else None,
              "sphere": {"views": len(SPHERE_VIEWS), "fov_deg": SPHERE_FOV_DEG,
                         "instances_carried": carried_instances,
                         "images_with_carried": carried_images, "note": sphere_note}
              if args.sphere else None,
              "person_fraction_by_camera": {str(k): round(sum(v) / len(v), 4)
                                            for k, v in sorted(fractions.items())}}
    print(json.dumps(report))
    return 0


def load_sam(device):
    """SAM 2.1 image predictor; the checkpoint is downloaded once to the cache."""
    import os
    import torch
    from sam2.build_sam import build_sam2
    from sam2.sam2_image_predictor import SAM2ImagePredictor
    checkpoint = os.environ.get(SAM_CHECKPOINT)
    if not checkpoint:
        cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "splatrig"
        checkpoint = cache / Path(SAM_URL).name
        if not checkpoint.is_file():
            cache.mkdir(parents=True, exist_ok=True)
            partial = checkpoint.with_suffix(".part")
            torch.hub.download_url_to_file(SAM_URL, str(partial), progress=False)
            partial.replace(checkpoint)
    return SAM2ImagePredictor(build_sam2(SAM_CONFIG, str(checkpoint), device=device))


def square_max(m, radius):
    """Maximum over a (2 radius + 1) square, as two 1-D passes (max is separable)."""
    import torch.nn.functional as F
    size = 2 * radius + 1
    m = F.max_pool2d(m, (size, 1), 1, (radius, 0))
    return F.max_pool2d(m, (1, size), 1, (0, radius))


def remove_specks(mask, radius=20):
    """Drop parts of a mask narrower than 2 x radius; keep the outline of the rest."""
    import torch
    device = "cuda" if torch.cuda.is_available() else "cpu"
    m = mask.to(device)[None, None].float()
    core = square_max(-square_max(-m, radius), radius)
    near = square_max(core, radius)[0, 0] > 0
    return mask & near.to(mask.device)


def sam_people(predictor, image, boxes, core, min_iou=0.4):
    """Union of SAM outlines for the person boxes and the operator's usual place.

    Of SAM's three outlines for the operator's place, the one closest to the place
    (intersection over union) is used, and only if that is at least `min_iou`; the
    highest-scoring outline can take in a partition or the floor. Specks are removed
    from every outline. Returns (mask, accepted), accepted None without a place.
    """
    import numpy as np
    import torch
    height, width = image.shape[1:]
    found = torch.zeros((height, width), dtype=torch.bool)
    rgb = image.permute(1, 2, 0).numpy()
    autocast = torch.autocast("cuda", dtype=torch.bfloat16) if torch.cuda.is_available() \
        else torch.autocast("cpu", enabled=False)
    accepted = None
    with torch.inference_mode(), autocast:
        predictor.set_image(rgb)
        if boxes:
            masks, _, _ = predictor.predict(box=np.array(boxes, dtype=np.float32),
                                            multimask_output=False)
            masks = np.asarray(masks).reshape(-1, height, width) > 0
            found |= remove_specks(torch.from_numpy(masks.any(0)))
        place = core.cpu()
        if place.any():
            rows, columns = torch.nonzero(place, as_tuple=True)
            centre = [float(columns.float().median()), float(rows.float().median())]
            frame = [int(columns.min()), int(rows.min()), int(columns.max()) + 1,
                     int(rows.max()) + 1]
            masks, _, _ = predictor.predict(
                point_coords=np.array([centre], dtype=np.float32), point_labels=np.array([1]),
                box=np.array(frame, dtype=np.float32), multimask_output=True)
            best, best_iou = None, 0.0
            for candidate in np.asarray(masks) > 0:
                outline = remove_specks(torch.from_numpy(candidate))
                union = float((outline | place).sum())
                iou = float((outline & place).sum()) / union if union else 0.0
                if iou > best_iou:
                    best, best_iou = outline, iou
            accepted = best is not None and best_iou >= min_iou
            if accepted:
                found |= best
    return found, accepted


if __name__ == "__main__":
    sys.exit(main())
