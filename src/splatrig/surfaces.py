# SPDX-License-Identifier: MIT
"""Evidence-based point selection and local resampling for CPU surface reconstruction."""

from __future__ import annotations

import math
import numpy as np
import open3d as o3d
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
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


def smooth_sheets(means, count, voxel, chunk=40000):
    """Find cells of a smooth surface that range noise has spread over several layers.

    A plane and then a quadric are fitted to the cells within four voxels, weighted by
    their returns. Cells within 2.5 residual deviations of a gently bent quadric are on
    the sheet. A sheet then continues along its planes into the neighbourhoods that are
    not smooth themselves, up to whatever stands on it. Returns the cells on a sheet, the
    weakly supported cells just off one, and every cell's position moved along the
    normal onto its sheet.
    """
    radius = 4 * voxel
    tree = cKDTree(means)
    padded = np.vstack((means, np.zeros(3)))
    weight = np.r_[count.astype(np.float64), 0.]
    on = np.zeros(len(means), bool)
    sheet = np.zeros(len(means), bool)
    stray = np.zeros(len(means), bool)
    spread = np.zeros(len(means))
    normal = np.zeros((len(means), 3))
    moved = np.array(means, dtype=np.float64)
    for start in range(0, len(means), chunk):
        part = slice(start, start + chunk)
        # A missing neighbour has the index of the zero-weight padding row.
        index = tree.query(means[part], k=96, distance_upper_bound=radius, workers=THREADS)[1]
        w = weight[index]
        total = w.sum(axis=1)
        q = padded[index]
        centre = np.einsum("mk,mkj->mj", w, q) / total[:, None]
        d = q - centre[:, None]
        values, axes = np.linalg.eigh(np.einsum("mk,mki,mkj->mij", w, d, d) /
                                      total[:, None, None])
        local = np.einsum("mkj,mji->mki", d, axes)
        h, x, y = local[..., 0], local[..., 1] / radius, local[..., 2] / radius
        basis = np.stack((np.ones_like(x), x, y, x * x, x * y, y * y), axis=-1)
        lhs = np.einsum("mk,mki,mkj->mij", w, basis, basis)
        lhs += 1e-9 * total[:, None, None] * np.eye(6)
        rhs = np.einsum("mk,mki,mk->mi", w, basis, h)
        fit = np.einsum("mki,mi->mk", basis, np.linalg.solve(lhs, rhs[..., None])[..., 0])
        bend = np.sqrt(np.einsum("mk,mk->m", w, fit * fit) / total)
        noise = np.sqrt(np.einsum("mk,mk->m", w, (h - fit) ** 2) / total)
        own = h[:, 0] - fit[:, 0]
        # At least twelve cells spread over two directions, bent less than a sixth of
        # a voxel, with residuals thinner than three quarters of one. No cell moves
        # farther than a voxel.
        smooth = ((index < len(means)).sum(axis=1) >= 12) & (values[:, 1] >= (radius / 6) ** 2)
        smooth &= (bend <= voxel / 6) & (noise <= .75 * voxel)
        near = np.abs(own) <= np.minimum(2.5 * noise, voxel) + 1e-6 * voxel
        sheet[part] = smooth
        on[part] = smooth & near
        spread[part] = noise
        normal[part] = axes[:, :, 0]
        # The returns of the neighbourhood lie in cells of this size on average. Within
        # two voxels of the sheet a cell with under half of that is the tail of the
        # noise; an object there hides the sheet and has the returns itself.
        typical = np.einsum("mk,mk->m", w, w) / total
        weak = np.where(np.abs(own) <= 2 * voxel, 0.5, 0.2) * typical
        stray[part] = smooth & ~near & (count[part] < weak)
        moved[part] = means[part] - own[:, None] * axes[:, :, 0]
    seeds, rest = np.flatnonzero(on), np.flatnonzero(~sheet)
    if len(seeds) and len(rest):
        # Next to a wall or an object the neighbourhood is not smooth, but the sheet
        # found beside it still passes underneath. Low things stand there too, so only
        # the core of the noise joins: a cell within 1.5 deviations and half a voxel
        # of the planes of three sheet cells in reach, on the plane of the cleanest.
        tree = cKDTree(moved[seeds])
        for start in range(0, len(rest), 100000):
            cells = rest[start:start + 100000]
            index = tree.query(means[cells], k=48, distance_upper_bound=radius,
                               workers=THREADS)[1]
            beside = seeds[np.minimum(index, len(seeds) - 1)]
            own = np.einsum("mkj,mkj->mk", means[cells][:, None] - moved[beside], normal[beside])
            fits = (index < len(seeds)) & (
                np.abs(own) <= np.minimum(1.5 * spread[beside], voxel / 2) + 1e-6 * voxel)
            joins = np.flatnonzero(fits.sum(axis=1) >= 3)
            best = np.where(fits[joins], spread[beside[joins]], np.inf).argmin(axis=1)
            cells = cells[joins]
            on[cells] = True
            moved[cells] = means[cells] - own[joins, best, None] * normal[beside[joins, best]]
    return on, stray, moved


def adaptive_samples(origins, ends, visibility, voxel):
    """Thin noisy smooth surfaces to one layer and resample supported, nonplanar
    regions with half-size bins from original returns."""
    p = ends[visibility.keep]
    o = origins[visibility.keep]
    if len(p) < 12:
        raise ValueError("Too few observations after visibility filtering")
    means, first, group, count = bins(p, voxel)
    keep = neighbourhood(means, voxel)
    on, stray, flat = smooth_sheets(means, count, voxel)
    on &= keep
    stray &= keep
    trusted = visibility.reliable(p)
    repeated = np.bincount(group, weights=trusted) > 0
    # Curvature is the variance perpendicular to the local plane divided by total variance.
    cloud = point_cloud(means)
    search = o3d.geometry.KDTreeSearchParamHybrid(radius=3 * voxel, max_nn=24)
    cloud.estimate_covariances(search)
    eig = np.linalg.eigvalsh(np.asarray(cloud.covariances))
    curved = eig[:, 0] > .025 * eig.sum(axis=1)
    detail = keep & repeated & curved & (count >= 3) & ~on & ~stray
    use = keep & ~detail & ~on & ~stray
    points, eyes = means[use], o[first[use]]
    good = repeated[use]
    sheet_samples = 0
    if on.any():
        # Layers of one surface land in the same bin once they are on its quadric.
        thin, lead, layer, size = bins(flat[on], voxel)
        # A surface along a bin boundary still falls on both sides of it.
        pairs = cKDTree(thin).query_pairs(voxel / 3, output_type="ndarray")
        if len(pairs):
            link = coo_matrix((np.ones(len(pairs), bool), pairs.T), shape=(len(thin),) * 2)
            _, label = connected_components(link, directed=False)
            _, lead_of, label = np.unique(label, return_index=True, return_inverse=True)
            total = np.bincount(label, weights=size)
            thin = np.column_stack([np.bincount(label, weights=x * size) / total
                                    for x in thin.T])
            lead, layer = lead[lead_of], label[layer]
        sheet_samples = len(thin)
        points = np.concatenate((points, thin))
        eyes = np.concatenate((eyes, o[first[on]][lead]))
        good = np.r_[good, np.bincount(layer, weights=repeated[on]) > 0]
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
             "isolated_cells": int((~keep).sum()), "sheet_cells": int(on.sum()),
             "sheet_samples": sheet_samples, "sheet_outlier_cells": int(stray.sum()),
             "detail_cells": int(detail.sum()),
             "fine_samples": int(len(points) - use.sum() - sheet_samples),
             "fine_voxel_m": voxel / 2,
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
