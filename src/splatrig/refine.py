# SPDX-License-Identifier: MIT
"""Photo-consistent camera poses: COLMAP rig SfM on the dataset views, put into the
LiDAR world frame.

The LiDAR trajectory and the gyro calibration put the views within a few degrees
and centimetres. 3DGS needs sub-pixel agreement between photographs, which only
the photographs can give. This step reconstructs the views with COLMAP, run
externally as a program. It treats each panorama's views as one rig, because
they were cut from one panorama with known rotations and known centres: one
shared centre, or one per lens when the dataset places the two lenses of the
camera apart. This is COLMAP's own recipe for 360° images, and it leaves one
pose per panorama instead of one per view.

The reconstruction has its own scale and axes. It is put into the LiDAR world
frame by a similarity: the rotation from the views' orientations (better
conditioned than the centres on a nearly straight path), then scale and offset
from the centres. Gravity and metres therefore come from the LiDAR.

The residuals between the refined and the LiDAR poses are reported. Large ones in
a stretch point at the trajectory or the camera clock there.

The step is accepted only when at least `min_registered` of the views are
registered. Then sparse/0 holds the refined poses and the COLMAP points (in
metres, world frame). image-poses.jsonl carries the refined poses, and
unregistered views are left out of both. Otherwise the dataset keeps the LiDAR
poses and the report says why.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess

from .geometry import Pose

CELL_PX = 20          # visibility grid for pair selection
TOP_PAIRS = 25        # most covisible partners per view
NEIGHBOUR_FRAMES = 3  # plus the same view this many panoramas before and after


# ---------- small linear algebra ----------
def rotation_matrix(q):
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(a):
    return [list(row) for row in zip(*a)]


def apply(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def angle_deg(a, b) -> float:
    """Angle of the rotation taking a to b."""
    trace = sum(a[k][i] * b[k][i] for i in range(3) for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1) / 2))))


def quaternion(m):
    """wxyz of a rotation matrix (w >= 0)."""
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = 2 * math.sqrt(1 + trace)
        q = (s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = 2 * math.sqrt(1 + m[0][0] - m[1][1] - m[2][2])
        q = ((m[2][1] - m[1][2]) / s, s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = 2 * math.sqrt(1 + m[1][1] - m[0][0] - m[2][2])
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s)
    else:
        s = 2 * math.sqrt(1 + m[2][2] - m[0][0] - m[1][1])
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4)
    n = math.sqrt(sum(v * v for v in q))
    q = tuple(v / n for v in q)
    return q if q[0] >= 0 else tuple(-v for v in q)


def nearest_rotation(m):
    """Closest rotation to a 3x3 matrix (polar factor, via the project's gyrocal)."""
    from .gyrocal import polar_rotation
    r = polar_rotation(tuple(tuple(row) for row in m))
    return [list(row) for row in r]


# ---------- alignment ----------
def align(reference: dict, solved: dict) -> dict:
    """Similarity taking solved camera poses onto reference ones.

    Both map name -> (R_world_camera, centre). The rotation is the chordal mean of
    R_ref R_solvedᵀ; scale and offset then fit the centres.
    """
    names = sorted(set(reference) & set(solved))
    if len(names) < 3:
        raise ValueError("Too few views in common to align the reconstruction")
    total = [[0.0] * 3 for _ in range(3)]
    for name in names:
        product = matmul(reference[name][0], transpose(solved[name][0]))
        for i in range(3):
            for j in range(3):
                total[i][j] += product[i][j]
    rotation = nearest_rotation(total)
    moved = {name: apply(rotation, solved[name][1]) for name in names}
    mean_s = [sum(moved[n][k] for n in names) / len(names) for k in range(3)]
    mean_r = [sum(reference[n][1][k] for n in names) / len(names) for k in range(3)]
    num = sum((moved[n][k] - mean_s[k]) * (reference[n][1][k] - mean_r[k])
              for n in names for k in range(3))
    den = sum((moved[n][k] - mean_s[k]) ** 2 for n in names for k in range(3))
    if den <= 0:
        raise ValueError("The reconstructed views do not move; cannot fix the scale")
    scale = num / den
    offset = [mean_r[k] - scale * mean_s[k] for k in range(3)]
    centre_error = sorted(math.dist([scale * moved[n][k] + offset[k] for k in range(3)],
                                    reference[n][1]) for n in names)
    angle_error = sorted(angle_deg(reference[n][0], matmul(rotation, solved[n][0]))
                         for n in names)
    return {"rotation": rotation, "scale": scale, "offset": offset, "views": len(names),
            "centre_error_m": {"median": round(centre_error[len(names) // 2], 4),
                               "max": round(centre_error[-1], 4)},
            "rotation_error_deg": {"median": round(angle_error[len(names) // 2], 3),
                                   "max": round(angle_error[-1], 3)}}


# ---------- pair selection ----------
def visible_points(points, T_world_camera: Pose, size, params, cell_px=CELL_PX,
                   near_m=0.3, depth_band=0.05):
    """Indices of map points a view sees: in front, inside the image, and within
    `depth_band` of the nearest point in their grid cell (so not behind a wall)."""
    width, height = size
    fx, fy, cx, cy = params
    camera_world = T_world_camera.inverse()
    (r00, r01, r02), (r10, r11, r12), (r20, r21, r22) = \
        rotation_matrix(camera_world.quaternion_wxyz)
    t0, t1, t2 = camera_world.translation
    columns = -(-width // cell_px)
    nearest, hits = {}, []
    for index, (x, y, z) in enumerate(points):
        zc = r20 * x + r21 * y + r22 * z + t2
        if zc <= near_m:
            continue
        u = fx * (r00 * x + r01 * y + r02 * z + t0) / zc + cx
        v = fy * (r10 * x + r11 * y + r12 * z + t1) / zc + cy
        if not (0 <= u < width and 0 <= v < height):
            continue
        cell = int(v) // cell_px * columns + int(u) // cell_px
        if zc < nearest.get(cell, math.inf):
            nearest[cell] = zc
        hits.append((cell, zc, index))
    return {index for cell, zc, index in hits if zc <= nearest[cell] * (1 + depth_band)}


_SHARED = {}


def _visible(job):
    pose, size, params = job
    return visible_points(_SHARED["points"], pose, size, params)


def visible_by_view(points, poses, size, params, workers=None):
    """visible_points for every pose, on several processes when there are many."""
    import os
    workers = workers or min(16, os.cpu_count() or 1)
    jobs = [(pose, size, params) for pose in poses]
    if workers < 2 or len(poses) < 32:
        return [visible_points(points, pose, size, params) for pose in poses]
    import multiprocessing
    _SHARED["points"] = points  # inherited by the forked workers, not pickled per job
    try:
        from .session import quiet_worker
        with multiprocessing.get_context("fork").Pool(workers, quiet_worker) as pool:
            return pool.map(_visible, jobs, chunksize=max(1, len(jobs) // (4 * workers)))
    finally:
        _SHARED.clear()


def select_pairs(views, points, size, params, *, top=TOP_PAIRS,
                 neighbours=NEIGHBOUR_FRAMES, max_points=40_000):
    """Matching pairs from the prior poses and the LiDAR map.

    views: (name, frame number, view id, Pose) per image. Each image is paired with
    its `top` most covisible images and with the same view `neighbours` panoramas
    before and after. This follows prior-pose-refine's selector: matching only
    pairs that see the same surfaces is the main saving over matching every pair.
    """
    stride = max(1, len(points) // max_points)
    sample = points[::stride]
    seen = visible_by_view(sample, [pose for _, _, _, pose in views], size, params)
    owners = {}
    for image, indices in enumerate(seen):
        for index in indices:
            owners.setdefault(index, []).append(image)
    shared = [dict() for _ in views]
    for images in owners.values():
        for a in images:
            counts = shared[a]
            for b in images:
                if a != b:
                    counts[b] = counts.get(b, 0) + 1
    pairs = set()
    for a, counts in enumerate(shared):
        for b, _ in sorted(counts.items(), key=lambda item: -item[1])[:top]:
            pairs.add((min(a, b), max(a, b)))
    by_slot = {(frame, view): image for image, (_, frame, view, _) in enumerate(views)}
    for a, (_, frame, view, _) in enumerate(views):
        for step in range(1, neighbours + 1):
            b = by_slot.get((frame + step, view))
            if b is not None:
                pairs.add((min(a, b), max(a, b)))
    return sorted((views[a][0], views[b][0]) for a, b in pairs)


# ---------- COLMAP text model ----------
def read_text_model(folder: Path):
    """(images {name: (R_world_camera, centre)}, points [(x, y, z, r, g, b)], mean
    reprojection error in px or None)."""
    images = {}
    lines = [line for line in (folder / "images.txt").read_text().splitlines()
             if not line.startswith("#")]
    for index in range(0, len(lines), 2):
        parts = lines[index].split()
        if len(parts) < 10:
            continue
        q = [float(v) for v in parts[1:5]]
        t = [float(v) for v in parts[5:8]]
        camera_world = rotation_matrix(q)
        world_camera = transpose(camera_world)
        images[parts[9]] = (world_camera, [-v for v in apply(world_camera, t)])
    points, errors = [], []
    for line in (folder / "points3D.txt").read_text().splitlines():
        if line.startswith("#") or not line.strip():
            continue
        parts = line.split()
        points.append((float(parts[1]), float(parts[2]), float(parts[3]),
                       int(parts[4]), int(parts[5]), int(parts[6])))
        if len(parts) > 8:  # with an observation track
            errors.append(float(parts[7]))
    return images, points, (sum(errors) / len(errors) if errors else None)


def write_model(sparse: Path, records, cameras_bin: bytes, cameras_txt: str, points):
    """cameras/images/points3D in .bin and .txt, without observation tracks."""
    for name in ("cameras", "images", "points3D"):
        for suffix in (".bin", ".txt"):
            path = sparse / (name + suffix)
            if path.exists():
                path.unlink()
    (sparse / "cameras.bin").write_bytes(cameras_bin)
    (sparse / "cameras.txt").write_text(cameras_txt, encoding="ascii")
    with (sparse / "images.bin").open("xb") as binary, \
            (sparse / "images.txt").open("x", encoding="ascii") as text:
        binary.write(struct.pack("<Q", len(records)))
        text.write("# IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME\n")
        text.write("# Poses refined by COLMAP rig SfM, in the LiDAR world frame.\n")
        for record in records:
            w2c = Pose.from_dict(record["T_world_camera"]).inverse()
            values = (*w2c.quaternion_wxyz, *w2c.translation)
            name = Path(record["image_path"]).name
            binary.write(struct.pack("<i7di", record["id"], *values, record["camera_id"]))
            binary.write(name.encode("ascii") + b"\0" + struct.pack("<Q", 0))
            text.write(f"{record['id']} " + " ".join(format(v, ".17g") for v in values)
                       + f" {record['camera_id']} {name}\n\n")
    with (sparse / "points3D.bin").open("xb") as binary, \
            (sparse / "points3D.txt").open("x", encoding="ascii") as text:
        binary.write(struct.pack("<Q", len(points)))
        text.write("# POINT3D_ID X Y Z R G B ERROR; COLMAP points, no observation tracks\n")
        for index, (x, y, z, r, g, b) in enumerate(points, 1):
            binary.write(struct.pack("<Q3d3BdQ", index, x, y, z, r, g, b, 0.0, 0))
            text.write(f"{index} {x:.17g} {y:.17g} {z:.17g} {r} {g} {b} 0\n")


# ---------- running COLMAP ----------
def colmap_program() -> str | None:
    return os.environ.get("SPLATRIG_COLMAP") or shutil.which("colmap")


def run(command, log: Path):
    log.parent.mkdir(parents=True, exist_ok=True)
    with log.open("ab") as stream:
        result = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT)
    if result.returncode != 0:
        raise ValueError(f"COLMAP {command[1]} failed; see {log}")


def rig_config(pose: dict) -> tuple[list, float]:
    """COLMAP rig cameras from one panorama's view poses, and how far apart the
    view centres are.

    The views keep the relative poses the dataset gives them. Their rotations are
    known exactly; their centres coincide or differ by the camera's lens spacing.
    A rig with spaced centres also gives the reconstruction its scale.
    """
    views = sorted(pose)
    reference, rig = views[0], []
    for view in views:
        entry = {"image_prefix": f"v{view}/"}
        if view == reference:
            entry["ref_sensor"] = True
        else:
            cam_from_rig = pose[view].inverse().compose(pose[reference])
            entry["cam_from_rig_rotation"] = list(cam_from_rig.quaternion_wxyz)
            entry["cam_from_rig_translation"] = [
                0.0 if abs(v) < 1e-9 else v for v in cam_from_rig.translation]
        rig.append(entry)
    apart = max(math.dist(pose[a].translation, pose[b].translation)
                for a in views for b in views)
    return rig, apart


def refine_poses(dataset: Path, work: Path, *, colmap=None, min_registered=0.9,
                 merge_lidar_points=True, gpu_workers=3, progress=None) -> dict:
    """Refine the dataset's poses in place (see the module docstring)."""
    import time
    colmap = colmap_program() if colmap is None else colmap
    if not colmap:
        return {"refined": False, "reason": "COLMAP not found (set SPLATRIG_COLMAP or PATH)"}
    records = [json.loads(line) for line in
               (dataset / "image-poses.jsonl").read_text(encoding="utf-8").splitlines()
               if line.strip()]
    cameras_txt = (dataset / "sparse/0/cameras.txt").read_text(encoding="ascii")
    intrinsics = {tuple(line.split()[1:]) for line in cameras_txt.splitlines()
                  if line.strip() and not line.startswith("#")}
    if len(intrinsics) != 1 or next(iter(intrinsics))[0] != "PINHOLE":
        return {"refined": False, "reason": "views do not share one PINHOLE intrinsic"}
    _, width, height, *params = next(iter(intrinsics))

    # One folder per view direction; frames share a file name across folders.
    frames = sorted({r["source_panorama_path"] for r in records})
    frame_index = {path: number for number, path in enumerate(frames, 1)}
    views = sorted({r["camera_id"] for r in records})
    work.mkdir(parents=True)
    (work / "images").mkdir()
    (work / "masks").mkdir()
    by_name = {}
    for record in records:
        local = f"v{record['camera_id']}/{frame_index[record['source_panorama_path']]:06d}.png"
        by_name[local] = record
        image = dataset / record["image_path"]
        target = work / "images" / local
        target.parent.mkdir(exist_ok=True)
        os.symlink(image.resolve(), target)
        mask = dataset / "masks" / Path(record["image_path"]).name
        if mask.is_file():
            (work / "masks" / target.parent.name).mkdir(exist_ok=True)
            os.symlink(mask.resolve(), work / "masks" / (local + ".png"))

    first = {}
    for record in records:
        first.setdefault(record["camera_id"], record)
    sample = [r for r in records if r["source_panorama_path"] == frames[0]]
    if len(sample) != len(views):
        return {"refined": False, "reason": "the first panorama does not have every view"}
    rig, apart = rig_config({r["camera_id"]: Pose.from_dict(r["T_world_camera"])
                             for r in sample})
    (work / "rig.json").write_text(json.dumps([{"cameras": rig}], indent=1))

    log, database = work / "colmap.log", work / "database.db"
    step = progress or (lambda name: None)
    seconds, started = {}, time.monotonic()

    def lap(name):
        nonlocal started
        now = time.monotonic()
        seconds[name] = round(now - started, 1)
        started = now

    from .depthmaps import read_points
    map_points = read_points(dataset / "points.ply")
    views = [(local, frame_index[r["source_panorama_path"]], r["camera_id"],
              Pose.from_dict(r["T_world_camera"])) for local, r in sorted(by_name.items())]
    pairs = select_pairs(views, map_points, (int(width), int(height)),
                         tuple(float(v) for v in params))
    if not pairs:
        return {"refined": False, "reason": "no image pair sees the same LiDAR points"}
    (work / "pairs.txt").write_text("".join(f"{a} {b}\n" for a, b in pairs))
    lap("pairs")
    step("features")
    run([colmap, "feature_extractor", "--database_path", str(database),
         "--image_path", str(work / "images"), "--ImageReader.mask_path", str(work / "masks"),
         "--ImageReader.camera_model", "PINHOLE", "--ImageReader.single_camera_per_folder", "1",
         "--ImageReader.camera_params", ",".join(params),
         "--FeatureExtraction.gpu_index", ",".join(["0"] * max(1, gpu_workers))], log)
    run([colmap, "rig_configurator", "--database_path", str(database),
         "--rig_config_path", str(work / "rig.json")], log)
    lap("features")
    step("matching")
    run([colmap, "matches_importer", "--database_path", str(database),
         "--match_list_path", str(work / "pairs.txt"), "--match_type", "pairs"], log)
    lap("matching")
    step("mapping")
    (work / "sparse").mkdir()
    run([colmap, "mapper", "--database_path", str(database), "--image_path",
         str(work / "images"), "--output_path", str(work / "sparse"),
         "--Mapper.ba_refine_focal_length", "0", "--Mapper.ba_refine_principal_point", "0",
         "--Mapper.ba_refine_extra_params", "0", "--Mapper.ba_refine_sensor_from_rig", "0"], log)
    models = []
    for model in sorted((work / "sparse").iterdir()):
        text = work / f"text-{model.name}"
        text.mkdir()
        run([colmap, "model_converter", "--input_path", str(model), "--output_path",
             str(text), "--output_type", "TXT"], log)
        models.append(read_text_model(text))
    if not models:
        return {"refined": False, "reason": "COLMAP registered no views"}
    solved, points, error = max(models, key=lambda m: len(m[0]))
    lap("mapping")
    registered = len(solved) / len(records)
    report = {"method": "COLMAP rig SfM (views of one panorama share a pose), "
                        "similarity to the LiDAR poses", "views": len(records),
              "pairs": len(pairs), "all_pairs": len(records) * (len(records) - 1) // 2,
              "registered": len(solved), "models": len(models), "colmap_points": len(points),
              "mean_reprojection_error_px": round(error, 3) if error is not None else None,
              "view_centres_apart_m": round(apart, 5), "seconds": seconds}
    if registered < min_registered:
        return {**report, "refined": False,
                "reason": f"only {registered:.0%} of the views registered "
                          f"(need {min_registered:.0%}); the LiDAR poses are kept"}

    reference = {}
    for local, record in by_name.items():
        p = Pose.from_dict(record["T_world_camera"])
        reference[local] = (rotation_matrix(p.quaternion_wxyz), list(p.translation))
    similarity = align(reference, solved)
    report["alignment"] = {k: v for k, v in similarity.items() if k not in ("rotation", "offset")}

    rotation, scale, offset = similarity["rotation"], similarity["scale"], similarity["offset"]
    kept = []
    for local, record in sorted(by_name.items(), key=lambda item: item[1]["id"]):
        if local not in solved:
            continue
        world_camera, centre = solved[local]
        refined_rotation = matmul(rotation, world_camera)
        refined_centre = [scale * v + o for v, o in zip(apply(rotation, centre), offset)]
        record = dict(record)
        record["T_world_camera"] = Pose(refined_centre,
                                        quaternion(refined_rotation)).to_dict()
        record["pose_source"] = "colmap_rig_sfm_aligned_to_lidar"
        kept.append(record)
    world_points = []
    for x, y, z, r, g, b in points:
        p = [scale * v + o for v, o in zip(apply(rotation, [x, y, z]), offset)]
        world_points.append((*p, r, g, b))
    if merge_lidar_points:
        # LiDAR covers the plain walls and ceilings that photographs give no points on.
        world_points.extend(lidar_points(dataset / "points.ply"))
    report["initial_points"] = {"colmap": len(points),
                                "lidar": len(world_points) - len(points)}
    cameras_bin = (dataset / "sparse/0/cameras.bin").read_bytes()
    write_model(dataset / "sparse/0", kept, cameras_bin, cameras_txt, world_points)
    poses = dataset / "image-poses.jsonl"
    poses.unlink()  # may be a hard link to another dataset's file
    poses.write_text("".join(json.dumps(r, separators=(",", ":")) + "\n" for r in kept),
                     encoding="utf-8")
    kept_ids = {r["id"] for r in kept}
    report["left_out"] = sorted(Path(r["image_path"]).name for r in records
                                if r["id"] not in kept_ids)
    return {**report, "refined": True}


def lidar_points(path: Path):
    """(x, y, z, r, g, b) of the dataset's coloured LiDAR map."""
    with path.open(encoding="ascii") as stream:
        count = None
        for line in stream:
            if line.startswith("element vertex "):
                count = int(line.split()[2])
            if line.strip() == "end_header":
                break
        result = []
        for _ in range(count or 0):
            x, y, z, r, g, b = stream.readline().split()[:6]
            result.append((float(x), float(y), float(z), int(r), int(g), int(b)))
    return result


def refine_dataset(dataset: Path, output: Path, *, colmap=None, progress=None) -> dict:
    """A new dataset folder: the given one (hard-linked) with refined poses.
    The source is not modified; the output appears only on success."""
    import tempfile
    from .export import new_output
    dataset = dataset.resolve()
    if not (dataset / "sparse/0/cameras.txt").is_file() or \
            not (dataset / "image-poses.jsonl").is_file():
        raise ValueError(f"{dataset} is not a SplatRig dataset folder")
    # Depth images belong to the old camera poses. Rebuild them only in the copy.
    depths = (dataset / "depths").is_dir()
    mesh = depths and (dataset / "depth-report.json").is_file()
    regenerate = {"depths"} if depths else set()
    if mesh:
        regenerate.update(("depth-confidence", "surface.ply", "depth-report.json"))
    with new_output(output, dataset) as root:
        for path in sorted(dataset.rglob("*")):
            if path.relative_to(dataset).parts[0] in regenerate:
                continue
            target = root / path.relative_to(dataset)
            if path.is_dir():
                target.mkdir(parents=True, exist_ok=True)
                continue
            try:
                os.link(path, target)
            except OSError:
                shutil.copy2(path, target)
        with tempfile.TemporaryDirectory(prefix=".colmap-", dir=output.resolve().parent) as t:
            report = refine_poses(root, Path(t) / "work", colmap=colmap, progress=progress)
        if not report["refined"]:
            raise ValueError(f"Poses not refined: {report['reason']}")
        if depths:
            from .depthmaps import scan_session, write_depth_maps, write_mesh_depth
            from .session import read_json
            if progress:
                progress("depth")
            if mesh:
                settings = read_json(dataset / "depth-report.json")
                report["depth"] = write_mesh_depth(root, root, session=scan_session(dataset),
                                                   poisson_depth=settings["poisson_depth"])
            else:
                report["depth"] = write_depth_maps(root)
    return {**report, "dataset": str(output.resolve()), "source_dataset": str(dataset)}
