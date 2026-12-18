# SPDX-License-Identifier: MIT
"""CPU worker for Poisson reconstruction and camera-Z images. Run in the mesh environment."""

from __future__ import annotations

import math
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys

import numpy as np
import open3d as o3d
from PIL import Image
from scipy.spatial import cKDTree

from .alignment import dataset_views, provenance
from .beamfit import make_scene, optimize_surface
from .depthmaps import png16_bytes, rotation_matrix
from .session import local_file, write_json
from .surfaces import adaptive_samples, neighbourhood, repair, solve, supported_faces
from .visibility import Visibility, replay_beams

NEAR_M, FAR_M = 0.3, 40.0
MIN_COSINE = 0.15
THREADS = 4


def reconstruct(path, centres, voxel, depth):
    """Orient normals towards the nearest capture centre and trim Poisson extrapolation."""
    cloud = o3d.io.read_point_cloud(str(path))
    xyz = np.asarray(cloud.points)
    if not len(xyz) or not np.isfinite(xyz).all():
        raise ValueError("Expected finite map points in points.ply")
    points = xyz[neighbourhood(xyz, voxel)]
    nearest = cKDTree(centres).query(points, workers=THREADS)[1]
    mesh, tree, stats = solve(points, centres[nearest], voxel, depth)
    return mesh, tree, {"input_points": len(xyz), **stats, "visibility": None}


def from_session(session, voxel, depth, *, report=None, path=None, optimize=False):
    origins, ends, times, info = replay_beams(session, report)
    if report is not None:
        cloud = o3d.io.read_point_cloud(str(path))
        xyz = np.asarray(cloud.points)
        if len(xyz) != report["voxel_points"] or info["synthetic"] != report["synthetic"]:
            raise ValueError("Expected the map from this LiDAR session")
        # An endpoint and its voxel mean are at most one voxel diagonal apart.
        tree = cKDTree(xyz)
        for start in range(0, len(ends), 250000):
            dist = tree.query(ends[start:start+250000], workers=THREADS,
                              distance_upper_bound=math.sqrt(3)*voxel+1e-5)[0]
            if not np.isfinite(dist).all():
                raise ValueError("LiDAR session does not match the exported point cloud")
        del tree, cloud, xyz
    visibility = Visibility(origins, ends, times, voxel)
    points, eyes, good, counts = adaptive_samples(origins, ends, visibility, voxel)
    del visibility
    if not optimize:
        del origins, ends, times
    mesh, tree, stats = solve(points, eyes, voxel, depth, adaptive=bool(counts["fine_samples"]))
    if optimize:
        stats.update(optimize_surface(mesh, tree, origins, ends, times, voxel))
    return mesh, tree, cKDTree(points[good]), {
        **info, **stats, "input_points": info["raw_points"], "visibility": counts}


def paint(mesh, dataset, revision):
    """Colour every vertex from the photos that see it: unmasked, facing the camera and
    with nothing in front. Vertices no photo sees are left mid grey and counted."""
    report, views = dataset_views(dataset)
    if report.get("pose_revision") != revision:
        raise ValueError("The photos and the LiDAR session have different pose revisions")
    vertices = np.asarray(mesh.vertices, dtype=np.float32)
    normals = np.asarray(o3d.geometry.TriangleMesh(mesh).compute_vertex_normals().vertex_normals,
                         dtype=np.float32)
    scene = make_scene(mesh)

    def seen(name):
        _, pose, (w, h), (fx, fy, cx, cy) = views[name]
        rotation = np.asarray(rotation_matrix(pose.quaternion_wxyz), dtype=np.float32)
        eye = np.asarray(pose.translation, dtype=np.float32)
        z = (vertices - eye) @ rotation[:, 2]
        ahead = np.flatnonzero((z > NEAR_M) & (z <= FAR_M))
        rays = vertices[ahead] - eye
        u = fx * (rays @ rotation[:, 0]) / z[ahead] + cx
        v = fy * (rays @ rotation[:, 1]) / z[ahead] + cy
        keep = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        ahead, rays, u, v = ahead[keep], rays[keep], u[keep], v[keep]
        distance = np.linalg.norm(rays, axis=1)
        facing = -np.einsum("ij,ij->i", rays, normals[ahead]) / distance
        keep = facing >= MIN_COSINE
        # A photo pixel covers far less than the gap between vertices, so read the
        # photo at a quarter of its size or less.
        step = max(1, min(w, h) // 256)
        with Image.open(local_file(dataset, f"images/{name}")) as photo:
            if photo.size != (w, h):
                raise ValueError(f"Photo size differs from the camera for {name}")
            pixels = np.asarray(photo.convert("RGB").reduce(step), dtype=np.float32)
        row = np.minimum((v / step).astype(np.intp), pixels.shape[0] - 1)
        column = np.minimum((u / step).astype(np.intp), pixels.shape[1] - 1)
        if (dataset / "masks" / name).is_file():
            with Image.open(dataset / "masks" / name) as mask:
                if mask.size != (w, h):
                    raise ValueError(f"Mask size differs from the camera for {name}")
                clear = np.asarray(mask.convert("L").reduce(step)) >= 250
            keep &= clear[row, column]
        ahead, rays, distance = ahead[keep], rays[keep], distance[keep]
        # The ray stops 2 cm and 1% short of its vertex, so the surface around the
        # vertex does not hide it.
        probe = np.empty((len(ahead), 6), dtype=np.float32)
        probe[:, :3] = eye
        probe[:, 3:] = rays * np.maximum(0, 1 - 0.02 / distance - 0.01)[:, None]
        hidden = scene.test_occlusions(o3d.core.Tensor.from_numpy(probe), tfar=1.0,
                                       nthreads=THREADS).numpy()
        ahead = ahead[~hidden]
        weight = (facing[keep] / distance**2)[~hidden]
        return ahead, pixels[row[keep][~hidden], column[keep][~hidden]] * weight[:, None], weight

    total = np.zeros((len(vertices), 3))
    weights = np.zeros(len(vertices))
    with ThreadPoolExecutor(max_workers=2) as pool:
        for index, colours, weight in pool.map(seen, views):
            total[index] += colours
            weights[index] += weight
    done = weights > 0
    colour = np.full((len(vertices), 3), 128 / 255)
    colour[done] = total[done] / weights[done, None] / 255
    mesh.vertex_colors = o3d.utility.Vector3dVector(colour)
    return {"photos": len(views), "colored_vertices": int(done.sum()),
            "uncolored_vertices": int((~done).sum()), "uncolored_rgb": [128, 128, 128]}


def finish(mesh, tree, voxel, output, stats, dataset=None):
    if "patch_triangles" not in stats:
        stats.update(repair(mesh, tree, voxel))
    if dataset is not None:
        stats["colors"] = paint(mesh, dataset, stats["pose_revision"])
    else:
        # Poisson hands back black for a cloud without colours; save no colour instead.
        mesh.vertex_colors = o3d.utility.Vector3dVector()
    if not mesh.has_triangles() or not o3d.io.write_triangle_mesh(str(output / "surface.ply"), mesh):
        raise ValueError("Could not save surface.ply")


def surface_only(session, output, voxel, depth, *, optimize=False, dataset=None):
    mesh, tree, _, stats = from_session(session, voxel, depth, optimize=optimize)
    finish(mesh, tree, voxel, output, stats, dataset)
    samples = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(tree.data.copy()))
    if not o3d.io.write_point_cloud(str(output / "points.ply"), samples):
        raise ValueError("Could not save surface samples")
    write_json(output / "surface-report.json",
               {"colors": None, **stats, "voxel_m": voxel, "open3d": o3d.__version__})


def ray_depth(scene, tree, pose, size, params, voxel, faces=None):
    """First intersection along R @ (x, y, 1). Its parameter is camera Z in metres."""
    w, h = size
    fx, fy, cx, cy = params
    rotation = np.asarray(rotation_matrix(pose.quaternion_wxyz), dtype=np.float32)
    x = (np.arange(w, dtype=np.float32) + 0.5 - cx) / fx
    depth = np.zeros((h, w), dtype=np.float32)
    supported = np.zeros((h, w), dtype=bool)
    for start in range(0, h, 128):
        stop = min(start + 128, h)
        y = (np.arange(start, stop, dtype=np.float32) + 0.5 - cy) / fy
        rays = np.empty((len(y), w, 6), dtype=np.float32)
        rays[:, :, :3] = pose.translation
        rays[:, :, 3:] = (rotation[:, 2] + x[:, None] * rotation[:, 0] +
                          y[:, None, None] * rotation[:, 1])
        hits = scene.cast_rays(o3d.core.Tensor.from_numpy(rays), nthreads=THREADS)
        z = hits["t_hit"].numpy()
        valid = (z > NEAR_M) & (z <= FAR_M)
        depth[start:stop][valid] = z[valid]
        directions = rays[:, :, 3:]
        cosine = np.abs(np.einsum("ijk,ijk->ij", directions, hits["primitive_normals"].numpy()))
        valid &= cosine >= MIN_COSINE * np.linalg.norm(directions, axis=-1)
        # A rejected first hit never reveals the hidden wall behind it.
        if faces is not None:
            ids = hits["primitive_ids"].numpy()
            supported[start:stop][valid] = faces[ids[valid]]
            continue
        points = pose.translation + directions[valid] * z[valid, None]
        distance = tree.query(points, distance_upper_bound=2 * voxel, workers=THREADS)[0]
        supported[start:stop][valid] = np.isfinite(distance)
    return depth, supported


def discontinuities(z, voxel):
    """Mark both pixels of a depth jump along either axis, including hole boundaries."""
    edges = np.zeros(z.shape, dtype=bool)
    for values, result in ((z, edges), (z.T, edges.T)):
        a, b = values[:, :-1], values[:, 1:]
        jumps = np.abs(a - b) > np.maximum(2 * voxel, 0.02 * np.minimum(a, b))
        result[:, :-1] |= jumps
        result[:, 1:] |= jumps
    return edges


def generate(dataset: Path, output: Path, depth=0, progress=None, session=None):
    report, views = dataset_views(dataset)
    voxel = float(report["voxel_size_m"])
    if not math.isfinite(voxel) or voxel <= 0:
        raise ValueError("Mesh depth needs a positive voxel_size_m")
    centres = np.asarray([pose.translation for _, pose, _, _ in views.values()])
    if session is None:
        mesh, tree, stats = reconstruct(dataset / "points.ply", centres, voxel, depth)
        trusted = tree
    else:
        mesh, tree, trusted, stats = from_session(session, voxel, depth, report=report,
                                                  path=dataset / "points.ply")
    (output / "depths").mkdir()
    (output / "depth-confidence").mkdir()
    finish(mesh, tree, voxel, output, stats)
    faces = supported_faces(mesh, trusted, voxel, stats["patch_triangles"])
    stats["supported_faces"] = int(faces.sum())
    scene = make_scene(mesh)

    def render(name):
        camera, pose, size, params = views[name]
        z, valid = ray_depth(scene, tree, pose, size, params, voxel, faces)
        valid &= ~discontinuities(z, voxel)
        if (dataset / "masks").is_dir():
            with Image.open(local_file(dataset, f"masks/{name}")) as mask:
                if mask.size != size:
                    raise ValueError(f"Mask size differs from the camera for {name}")
                valid &= np.asarray(mask.convert("L")) > 0
        mm = np.rint(np.where(valid, z, 0) * 1000).astype(">u2")
        (output / "depths" / name).write_bytes(png16_bytes(*size, map(bytes, mm)))
        Image.fromarray(valid.astype(np.uint8) * 255).save(output / "depth-confidence" / name)
        return {"image": name, "camera_id": camera,
                "hit_fraction": float((z > 0).mean()), "valid_fraction": float(valid.mean())}

    fractions = []
    with ThreadPoolExecutor(max_workers=2) as pool:
        for row in pool.map(render, views):
            fractions.append(row)
            if progress:
                progress(len(fractions), len(views))
    coverage = [r["valid_fraction"] for r in fractions]
    if not max(coverage):
        raise ValueError("No supported depth pixels in any view. Check camera poses and map scale")
    result = {**provenance(report), **stats, "depth_maps": len(views),
              "source": "LiDAR Poisson surface, first ray hit", "open3d": o3d.__version__,
              "format": "16-bit PNG, camera Z in millimetres, 0 = no data",
              "voxel_m": voxel, "support_m": 2 * voxel, "minimum_incidence_cosine": MIN_COSINE,
              "near_m": NEAR_M, "far_m": FAR_M, "render_scale": 1,
              "covered_fraction": {"median": float(np.median(coverage)), "min": min(coverage)},
              "empty_images": [r["image"] for r in fractions if not r["valid_fraction"]]}
    write_json(output / "depth-report.json", {**result, "views": fractions})
    return result


if __name__ == "__main__":
    try:
        if sys.argv[1] == "--surface":
            options = sys.argv[6:]
            surface_only(Path(sys.argv[2]), Path(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5]),
                         optimize="--optimize" in options,
                         dataset=Path(options[options.index("--colors") + 1])
                         if "--colors" in options else None)
        else:
            generate(Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3]),
                     session=Path(sys.argv[4]) if len(sys.argv) > 4 else None,
                     progress=lambda n, total: print("mesh-view", n, total, flush=True))
    except (OSError, RuntimeError, KeyError, ValueError, TypeError) as error:
        sys.exit(f"Mesh depth failed: {error}")
