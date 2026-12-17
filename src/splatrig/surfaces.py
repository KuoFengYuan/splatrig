# SPDX-License-Identifier: MIT
"""Evidence-based point selection and local resampling for CPU surface reconstruction."""

from __future__ import annotations

import math
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

THREADS = 6


def bins(points, side):
    cells = np.floor(points.astype(np.float64) / side).astype(np.int64)
    cells -= cells.min(axis=0)
    shape = cells.max(axis=0) + 1
    if math.prod(map(int, shape)) >= 2**63:
        raise ValueError("Voxel bounds too large")
    keys = (cells[:, 0] * shape[1] + cells[:, 1]) * shape[2] + cells[:, 2]
    _, first, group, count = np.unique(keys, return_index=True, return_inverse=True,
                                        return_counts=True)
    means = np.column_stack([np.bincount(group, weights=x) / count for x in points.T])
    return means, first, group, count


def neighbourhood(points, voxel):
    neighbours = cKDTree(points).query_ball_point(points, 3 * voxel, return_length=True,
                                                   workers=THREADS)
    return neighbours >= 4


def point_cloud(points):
    return o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.ascontiguousarray(points)))


def adaptive_samples(origins, ends, visibility, voxel):
    """Replace supported, nonplanar regions with half-size bins from original returns."""
    p = ends[visibility.keep]
    o = origins[visibility.keep]
    if len(p) < 12:
        raise ValueError("Too few observations after visibility filtering")
    means, first, group, count = bins(p, voxel)
    keep = neighbourhood(means, voxel)
    trusted = visibility.reliable(p)
    repeated = np.bincount(group, weights=trusted) > 0
    # Curvature is the variance perpendicular to the local plane divided by total variance.
    cloud = point_cloud(means)
    search = o3d.geometry.KDTreeSearchParamHybrid(radius=3 * voxel, max_nn=24)
    cloud.estimate_covariances(search)
    eig = np.linalg.eigvalsh(np.asarray(cloud.covariances))
    curved = eig[:, 0] > .025 * eig.sum(axis=1)
    detail = keep & repeated & curved & (count >= 3)
    use = keep & ~detail
    points, eyes = means[use], o[first[use]]
    good = repeated[use]
    if detail.any():
        take = detail[group]
        fine, first, sub, _ = bins(p[take], voxel / 2)
        points = np.concatenate((points, fine))
        eyes = np.concatenate((eyes, o[take][first]))
        good = np.r_[good, np.bincount(sub, weights=trusted[take]) > 0]
    # A short scan cannot distinguish transient surfaces by time.
    if visibility.windows < 2:
        good[:] = True
    stats = {**visibility.stats(), "coarse_cells": len(means),
             "isolated_cells": int((~keep).sum()), "detail_cells": int(detail.sum()),
             "fine_samples": int(len(points) - use.sum()), "fine_voxel_m": voxel / 2,
             "trusted_samples": int(good.sum())}
    return points, eyes, good, stats


def solve(points, eyes, voxel, depth, *, adaptive=False):
    if len(points) < 12:
        raise ValueError("Too few neighbouring LiDAR points to reconstruct a surface")
    extent = float(np.ptp(points, axis=0).max())
    if not extent > 0:
        raise ValueError("Expected finite map points with nonzero extent")
    spacing = voxel / 2 if adaptive else voxel
    if not depth:
        depth = max(5, min(12 if adaptive else 11, math.ceil(math.log2(1.1 * extent / spacing))))
    cloud = point_cloud(points)
    cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
        radius=(3 if adaptive else 4) * voxel, max_nn=30))
    normals = np.asarray(cloud.normals)
    normals[np.einsum("ij,ij->i", eyes - points, normals) < 0] *= -1
    mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
        cloud, depth=depth, n_threads=THREADS)
    tree = cKDTree(points)
    vertices = np.asarray(mesh.vertices)
    distance = tree.query(vertices, workers=THREADS)[0]
    unsupported = distance > (2 if adaptive else 3) * voxel
    mesh.remove_vertices_by_mask(unsupported)
    mesh.remove_duplicated_vertices().remove_degenerate_triangles().remove_duplicated_triangles()
    if not mesh.has_triangles():
        raise ValueError("No triangles close to measured LiDAR returns")
    v = np.asarray(mesh.vertices)
    f = np.asarray(mesh.triangles)
    tiny = np.empty(len(f), dtype=bool)
    for i in range(0, len(f), 200000):
        t = v[f[i:i+200000]]
        cross = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        tiny[i:i+len(t)] = np.linalg.norm(cross, axis=1) <= 2e-12
    mesh.remove_triangles_by_mask(tiny)
    mesh.remove_non_manifold_edges().remove_unreferenced_vertices()
    stats = {"kept_points": len(points), "poisson_depth": depth,
             "trimmed_vertices": int(unsupported.sum()), "triangles": len(mesh.triangles)}
    return mesh, tree, stats


def boundary_edges(faces, n):
    """Return oriented edges with exactly one incident face, reversed for a patch."""
    packed = np.empty((3, len(faces)), dtype=np.int64)
    for i in range(3):
        a, b = faces[:, i], faces[:, i - 1]
        key = np.minimum(a, b).astype(np.int64) * n + np.maximum(a, b)
        packed[i] = key * 2 + (a > b)
    packed = np.sort(packed.ravel())
    same = packed[1:] // 2 == packed[:-1] // 2
    edge = packed[~(np.r_[False, same] | np.r_[same, False])]
    a, b = np.divmod(edge // 2, n)
    rev = edge % 2 == 1
    return np.column_stack((np.where(rev, b, a), np.where(rev, a, b)))


def repair(mesh, samples, voxel, *, verify=None):
    """Close small, simple, near-planar inner loops without crossing concavities."""
    mesh.compute_vertex_normals()
    normals = np.asarray(mesh.vertex_normals)
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    edges = boundary_edges(f, len(v))
    degree = np.bincount(edges.ravel(), minlength=len(v))
    successor = {int(a): int(b) for a, b in edges if degree[a] == 2 and degree[b] == 2}
    extra, patches = [], []
    while successor:
        start = next(iter(successor))
        loop, vertex = [], start
        while vertex in successor:
            loop.append(vertex)
            vertex = successor.pop(vertex)
        if vertex != start or not 3 <= len(loop) <= 48:
            continue
        ring = v[loop]
        centre = ring.mean(axis=0)
        delta = ring - centre
        if (np.linalg.norm(delta, axis=1).max() > 2 * voxel or
                np.linalg.norm(ring - np.roll(ring, 1, axis=0), axis=1).sum() > 10 * voxel):
            continue
        normal = normals[loop].mean(axis=0)
        if np.linalg.norm(normal) < .92:
            continue
        normal /= np.linalg.norm(normal)
        cross = np.cross(delta, np.roll(delta, -1, axis=0))
        if (np.max(np.abs(delta @ normal)) > .2 * voxel or
                np.min(cross @ normal) <= 2e-12 or
                samples.query(centre, distance_upper_bound=2 * voxel)[0] == np.inf):
            continue
        index = len(v) + len(extra)
        extra.append(centre)
        patches.extend((a, b, index) for a, b in zip(loop, loop[1:] + loop[:1]))
    candidates = len(extra)
    if patches and verify is not None:
        faces = np.asarray(patches, dtype=np.int64)
        accepted = verify(np.vstack((v, extra)), faces, len(v))
        ids = faces[:, 2] - len(v)
        faces[:, 2] = len(v) + np.cumsum(accepted)[ids] - 1
        patches = faces[accepted[ids]].tolist()
        extra = np.asarray(extra)[accepted].tolist()
    if patches:
        mesh.vertices = o3d.utility.Vector3dVector(np.vstack((v, extra)))
        mesh.triangles = o3d.utility.Vector3iVector(np.vstack((f, patches)))
        mesh.compute_vertex_normals()
    return {"filled_holes": len(extra), "patch_triangles": len(patches),
            "rejected_patches": candidates - len(extra),
            "boundary_edges_before": len(edges), "boundary_edges": len(edges) - len(patches),
            "triangles": len(mesh.triangles), "vertices": len(mesh.vertices)}


def supported_faces(mesh, trusted, voxel, patches):
    """Certify the entire face by the distance to a sample plus its bounding radius."""
    v = np.asarray(mesh.vertices)
    f = np.asarray(mesh.triangles)
    result = np.zeros(len(f), bool)
    stop = len(f) - patches
    for i in range(0, stop, 100000):
        triangles = v[f[i:min(stop, i+100000)]]
        centres = triangles.mean(axis=1)
        radii = np.linalg.norm(triangles - centres[:, None], axis=2).max(axis=1)
        distance = trusted.query(centres, workers=THREADS, distance_upper_bound=2 * voxel)[0]
        result[i:i+len(centres)] = distance + radii <= 2 * voxel
    return result
