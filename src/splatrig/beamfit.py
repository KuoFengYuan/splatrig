# SPDX-License-Identifier: MIT
"""Optional fixed-pose refinement for a standalone LiDAR surface."""

from __future__ import annotations

import numpy as np
import open3d as o3d
from scipy.sparse import csr_matrix

from .surfaces import boundary_edges, repair

THREADS = 4
MIN_SPAN_NS = 200_000_000
BATCH = 200_000


def make_scene(mesh):
    scene = o3d.t.geometry.RaycastingScene(nthreads=THREADS)
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    return scene


def batches(origins, ends, times):
    for start in range(0, len(times), BATCH):
        take = slice(start, start + BATCH)
        vector = ends[take] - origins[take]
        distance = np.linalg.norm(vector, axis=1)
        if not np.isfinite(distance).all() or np.any(distance <= 0):
            raise ValueError("Invalid world-space LiDAR range")
        rays = np.column_stack((origins[take], vector / distance[:, None])).astype("f4", copy=False)
        yield rays, distance, times[take]


class Evidence:
    """Keep time spans in integer nanoseconds, including across batch boundaries."""

    def __init__(self, size):
        self.count = np.zeros(size, dtype=np.int64)
        self.first = np.full(size, np.iinfo(np.int64).max, dtype=np.int64)
        self.last = np.full(size, np.iinfo(np.int64).min, dtype=np.int64)

    def add(self, ids, t):
        np.add.at(self.count, ids, 1)
        np.minimum.at(self.first, ids, t)
        np.maximum.at(self.last, ids, t)

    def repeated(self):
        ok = self.count >= 3
        ok[ok] = (self.last[ok] - self.first[ok]) >= MIN_SPAN_NS
        return ok


def check_patches(vertices, faces, base, beams, voxel):
    """A proposed patch needs repeated direct hits and no observed free space."""
    group = faces[:, 2] - base
    used, compact = np.unique(faces.ravel(), return_inverse=True)
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices[used]),
                                     o3d.utility.Vector3iVector(compact.reshape(-1, 3)))
    scene = make_scene(mesh)
    support = Evidence(len(vertices) - base)
    crossed = np.zeros(len(support.count), dtype=bool)
    for rays, distance, t in batches(*beams):
        # A nearer candidate may be rejected. Check every intersection, including
        # other candidates behind it, and count a shared edge once per ray.
        hit = scene.list_intersections(o3d.core.Tensor.from_numpy(rays), nthreads=THREADS)
        ray = hit["ray_ids"].numpy()
        patch = group[hit["primitive_ids"].numpy()]
        gap = hit["t_hit"].numpy() - distance[ray]
        crossed[patch[gap < -voxel]] = True
        near = np.abs(gap) <= (2 / 3) * voxel
        keys = np.unique(ray[near].astype(np.int64) * len(crossed) + patch[near])
        support.add(keys % len(crossed), t[keys // len(crossed)])
    return support.repeated() & ~crossed


def trim_occluders(mesh, beams, voxel):
    """Remove only unsupported boundary faces hiding a better second intersection."""
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    boundary = boundary_edges(f, len(v))
    if not len(boundary):
        return 0
    # Restrict the search to faces incident to an actual open edge.
    keys = boundary[:, 0] * len(v) + boundary[:, 1]
    rim = np.zeros(len(f), bool)
    for j in range(3):
        key = f[:, j].astype(np.int64) * len(v) + f[:, j - 1]
        rim |= np.isin(key, keys, kind="sort")
    candidates = np.flatnonzero(rim)
    index = np.full(len(f), -1, dtype=np.int32)
    index[candidates] = np.arange(len(candidates))
    support = np.zeros(len(candidates), bool)
    behind = Evidence(len(candidates))
    scene = make_scene(mesh)
    for rays, distance, t in batches(*beams):
        hit = scene.cast_rays(o3d.core.Tensor.from_numpy(rays), nthreads=THREADS)
        z = hit["t_hit"].numpy()
        face = np.full(len(z), -1, dtype=np.int32)
        valid = np.isfinite(z)
        face[valid] = index[hit["primitive_ids"].numpy()[valid]]
        support[face[(face >= 0) & (np.abs(z - distance) <= voxel)]] = True
        early = (face >= 0) & (z < distance - 1.5 * voxel)
        if not early.any():
            continue
        second = rays[early]
        offset = z[early] + .03 * voxel
        second[:, :3] += offset[:, None] * second[:, 3:]
        hit = scene.cast_rays(o3d.core.Tensor.from_numpy(second), nthreads=THREADS)
        match = abs(hit["t_hit"].numpy() + offset - distance[early]) <= voxel
        behind.add(face[early][match], t[early][match])
    remove = candidates[behind.repeated() & ~support]
    if len(remove):
        mesh.remove_triangles_by_index(remove.tolist())
        mesh.remove_unreferenced_vertices()
    return len(remove)


def safe_displacement(vertices, faces, step):
    """Bound the change of each triangle's oriented area, independently of its neighbours."""
    scale = np.ones(len(vertices))
    length = np.linalg.norm(step, axis=1)
    for start in range(0, len(faces), BATCH):
        ids = faces[start:start+BATCH]
        a, b, c = vertices[ids].transpose(1, 0, 2)
        ab, ac, bc = b - a, c - a, c - b
        area = np.linalg.norm(np.cross(ab, ac), axis=1)
        if np.any(area <= 2e-12):
            raise ValueError("Degenerate input triangle before LiDAR refinement")
        x, y, z = length[ids].T
        # Expanding the cross product gives three displacement terms, each
        # multiplied by the opposite edge, and three pairwise products. The
        # bound still holds if an adjacent face reduces any individual step.
        bound = (x * np.linalg.norm(bc, axis=1) + y * np.linalg.norm(ac, axis=1)
                 + z * np.linalg.norm(ab, axis=1) + x*y + y*z + z*x)
        margin = np.minimum(.35 * area, .8 * (area - 2e-12))
        factor = margin / np.maximum(bound, margin)
        np.minimum.at(scale, ids, factor[:, None])
    return step * scale[:, None]


def refit(mesh, beams, voxel):
    """Distribute robust point-to-plane residuals with triangle barycentrics."""
    mesh.compute_vertex_normals()
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    n = np.asarray(mesh.vertex_normals)
    scene = make_scene(mesh)
    seen = Evidence(len(v))
    rhs, confidence = np.zeros((2, len(v)))
    for rays, distance, t in batches(*beams):
        hit = scene.cast_rays(o3d.core.Tensor.from_numpy(rays), nthreads=THREADS)
        gap = distance - hit["t_hit"].numpy()
        normal = hit["primitive_normals"].numpy()
        cosine = np.sum(rays[:, 3:] * normal, axis=1)
        valid = (np.abs(gap) < 1.5 * voxel) & (np.abs(cosine) > .2)
        ids = f[hit["primitive_ids"].numpy()[valid]]
        uv = hit["primitive_uvs"].numpy()[valid]
        bary = np.column_stack((1 - uv.sum(axis=1), uv))
        projection = np.einsum("ijk,ik->ij", n[ids], normal[valid])
        residual = gap[valid] * cosine[valid]
        weight = np.maximum(bary, 0) * np.clip((projection - .5) / .45, 0, 1)
        weight /= 1 + (residual[:, None] / (.4 * voxel)) ** 2
        rows, cols = np.where(weight > .1)
        seen.add(ids[rows, cols], t[valid][rows])
        np.add.at(rhs, ids, weight * projection * residual[:, None])
        np.add.at(confidence, ids, weight * projection**2)
    del scene
    # Diffuse displacements along smooth faces. Keep creases and opening rims fixed.
    graph = csr_matrix((np.ones(f.size, dtype="f4"),
                        (f.ravel(), np.roll(f, 1, axis=1).ravel())), shape=(len(v), len(v)))
    graph = graph + graph.T
    for i in range(0, len(v), BATCH):
        j = min(i + BATCH, len(v))
        sl = slice(graph.indptr[i], graph.indptr[j])
        other = n[graph.indices[sl]]
        source = np.repeat(n[i:j], np.diff(graph.indptr[i:j+1]), axis=0)
        graph.data[sl] = np.clip((np.sum(source * other, axis=1) - .8) / .18, 0, 1)**2
    degree = np.asarray(graph.sum(axis=1)).ravel()
    active = seen.repeated() & (degree >= 3)
    active[boundary_edges(f, len(v)).ravel()] = False
    shift = np.zeros(len(v))
    for _ in range(5):
        shift = (rhs + 3 * (graph @ shift)) / (confidence + 1 + 3 * degree)
        shift[~active] = 0
    step = safe_displacement(v, f, n * np.clip(shift, -.2 * voxel, .2 * voxel)[:, None])
    v[:] += step
    mesh.compute_vertex_normals()
    length = np.linalg.norm(step, axis=1)
    return {"moved_vertices": int(np.count_nonzero(length)), "max_shift_m": float(length.max())}


def optimize_surface(mesh, samples, origins, ends, times, voxel):
    """Leave the pose revision unchanged. Run verification after all vertex motion."""
    beams = origins, ends, times
    removed = trim_occluders(mesh, beams, voxel)
    fit = refit(mesh, beams, voxel)

    def verify(vertices, faces, base):
        return check_patches(vertices, faces, base, beams, voxel)

    patches = repair(mesh, samples, voxel, verify=verify)
    return {**patches, "optimization": {**fit, "rays": len(times), "removed_faces": removed,
            "min_span_ns": MIN_SPAN_NS, "min_returns": 3, "fixed_poses": True}}
