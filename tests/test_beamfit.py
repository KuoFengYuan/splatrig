# SPDX-License-Identifier: MIT
"""Analytic planes, duplicated edges and through-rays for optional LiDAR fitting."""

import importlib.util
import unittest
from unittest.mock import patch


@unittest.skipUnless(all(importlib.util.find_spec(n) for n in ("numpy", "scipy", "open3d")),
                     "install the mesh extra")
class BeamFitTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        import open3d as o3d
        from splatrig import beamfit

        self.np = np
        self.o3d = o3d
        self.fit = beamfit

    def mesh(self, xyz, faces):
        geo = self.o3d.geometry
        utility = self.o3d.utility
        return geo.TriangleMesh(utility.Vector3dVector(xyz), utility.Vector3iVector(faces))

    def beams(self, heights, *, interval=100_000_000):
        np = self.np
        origins = np.zeros((len(heights), 3), dtype="f4")
        targets = origins.copy()
        targets[:, 2] = heights
        times = np.arange(len(heights), dtype="i8") * interval + 1_700_000_000_123_456_789
        return origins, targets, times

    def test_span_is_exact_across_batches(self):
        fit = self.fit
        with patch.object(fit, "BATCH", 2):
            for last, ok in ((199_999_999, False), (200_000_000, True)):
                support = fit.Evidence(2)
                beams = self.beams([1, 1, 1])
                beams[2][-1] = beams[2][0] + last
                for _, _, t in fit.batches(*beams):
                    support.add(self.np.zeros(len(t), dtype="i4"), t)
                self.assertEqual(support.repeated().tolist(), [ok, False])

    def test_trim_needs_a_repeated_better_hit_and_no_direct_support(self):
        vertices = [(x, y, z) for z in (1, 2) for x, y in ((-1, -1), (1, -1), (0, 1))]
        for ranges, expected in (([2, 2, 2], 1), ([2, 2, 2, 1], 0), ([2, 2], 0),
                                 ([2.1, 2.1, 2.1], 0)):
            with self.subTest(ranges=ranges):
                m = self.mesh(vertices, [(0, 1, 2), (3, 4, 5)])
                self.assertEqual(self.fit.trim_occluders(m, self.beams(ranges), .03), expected)
                self.assertEqual(len(m.triangles), 2 - expected)
                if expected:
                    self.np.testing.assert_equal(self.np.asarray(m.vertices)[:, 2], 2)

    def test_patch_checks_all_intersections_and_counts_shared_edges_once(self):
        np = self.np
        # Two fans on one ray. The front one conflicts, the back one has support.
        corners = [(x, y, z) for z in (1, 2)
                   for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        v = np.array(corners + [(0, 0, 1), (0, 0, 2)], dtype=float)
        faces = np.array([(4*j+i, 4*j+(i+1) % 4, 8+j) for j in (0, 1) for i in range(4)])
        for ranges, expected in (([2, 2, 2], [False, True]), ([1, 1, 1], [True, False]),
                                 ([1, 1], [False, False]), ([2, 2, 2, 3], [False, False])):
            with self.subTest(ranges=ranges):
                accepted = self.fit.check_patches(v, faces, 8,
                                                  self.beams(ranges, interval=200_000_000), .03)
                self.assertEqual(accepted.tolist(), expected)

    def test_patch_remaps_indices_after_rejection(self):
        from scipy.spatial import cKDTree
        from splatrig.surfaces import repair

        v = [(c + x*r, y*r, 1.) for c in (-2., 2.) for r in (.6, .02)
             for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        faces = []
        for start in (0, 8):
            for i in range(4):
                a, b = start + i, start + (i + 1) % 4
                faces.extend([(a, b, b+4), (b+4, a+4, a)])
        m = self.mesh(v, faces)
        report = repair(m, cKDTree(v), .03, verify=lambda p, f, i: p[i:, 0] > 0)
        self.assertEqual(report["rejected_patches"], 1)
        self.assertEqual(report["filled_holes"], 1)
        self.assertEqual(report["boundary_edges"], 12)
        self.assertEqual(len(m.vertices), 17)
        self.np.testing.assert_equal(self.np.asarray(m.triangles)[-4:, 2], 16)
        self.np.testing.assert_allclose(self.np.asarray(m.vertices)[16], [2, 0, 1])

    def test_refit_moves_only_observed_interior_and_limits_motion(self):
        v = [(-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1), (0, 0, 1)]
        for interval, moved in ((0, 0), (100_000_000, 1)):
            m = self.mesh(v, [(a, (a+1) % 4, 4) for a in range(4)])
            info = self.fit.refit(m, self.beams([1.02]*8, interval=interval), .03)
            self.assertEqual(info["moved_vertices"], moved)
            updated = self.np.asarray(m.vertices)
            self.np.testing.assert_array_equal(updated[:4], v[:4])
            if moved:
                self.assertGreater(updated[4, 2], 1.)
                self.assertLessEqual(info["max_shift_m"], .00600001)

    def test_thin_faces_do_not_cancel_moves_elsewhere(self):
        np = self.np
        # A chain of thin faces with identical offsets. Freezing a whole face
        # at once propagates rejection and used to cancel the unrelated move.
        n = 16
        v = np.array([[x, j*.00001, 0.] for j in range(n) for x in (0., 1.)]
                     + [[3., 0., 0.], [4., 0., 0.], [3., 1., 0.]])
        f = np.array([[i, i+1, i+2] for i in range(2*n-2)] + [[2*n, 2*n+1, 2*n+2]])
        change = np.zeros_like(v)
        change[2:2*n, 1] = -.001
        change[-1, 2] = .002
        step = self.fit.safe_displacement(v, f, change)
        self.assertEqual(step[-1, 2], .002)
        self.assertTrue(np.all(np.diff((v+step)[:2*n:2, 1]) > 0))

    def test_degeneracy_or_flip_backs_off_local_move(self):
        np = self.np
        v = np.array([[0., 0., 0.], [1., 0., 0.], [0., .001, 0.]])
        change = np.zeros_like(v)
        change[2, 1] = -.004
        step = self.fit.safe_displacement(v, np.array([[0, 1, 2]]), change)
        self.assertGreaterEqual((v + step)[2, 1], .00055)

    def test_shared_vertex_limits_preserve_oriented_area_across_batches(self):
        np = self.np
        rng = np.random.default_rng(4521)
        v = rng.normal(size=(97, 3))
        f = np.asarray([[i, i+1, i+2] for i in range(len(v)-2)])
        step = rng.normal(size=v.shape) * 5
        with patch.object(self.fit, "BATCH", 7):
            limited = self.fit.safe_displacement(v, f, step)

        def area(xyz):
            a, b, c = xyz[f].transpose(1, 0, 2)
            return np.cross(b-a, c-a)

        before = area(v)
        after = area(v + limited)
        self.assertTrue(np.all(np.linalg.norm(after - before, axis=1)
                               <= .350001 * np.linalg.norm(before, axis=1)))
