# SPDX-License-Identifier: MIT
"""Checks for return filtering, conservative patches and metric depth handoff."""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from splatrig.depthmaps import build_surface, png16_bytes, scan_session
from splatrig.geometry import Pose, Trajectory
from splatrig.pointlog import PointLogWriter
from splatrig.session import write_json, write_jsonl
from splatrig.subsets import metric_tiff
from splatrig.train import train_options


class MetricTests(unittest.TestCase):
    def test_tiff_values_with_and_without_pillow(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "depth.png"
            raw = png16_bytes(4, 1, [[0, 1, 2000, 65535]])
            src.write_bytes(raw)
            for name, modules in (("default", {}), ("portable", {"PIL": None})):
                dest = Path(tmp) / (name + ".tif")
                with patch.dict("sys.modules", modules):
                    self.assertTrue(metric_tiff(src, dest))
                data = dest.read_bytes()
                endian = "<" if data[:2] == b"II" else ">"
                number, start = struct.unpack_from(endian+"HI", data, 2)
                self.assertEqual(number, 42)
                count, = struct.unpack_from(endian+"H", data, start)
                tags = {}
                for i in range(count):
                    off = start + 2 + i * 12
                    tag, kind = struct.unpack_from(endian+"HH", data, off)
                    tags[tag] = struct.unpack_from(endian + ("H" if kind == 3 else "I"),
                                                   data, off+8)[0]
                self.assertEqual((tags[256], tags[257], tags[258], tags[339]), (4, 1, 32, 3))
                values = struct.unpack_from(endian+"4f", data, tags[273])
                for actual, expected in zip(values, (0, .001, 2, 65.535)):
                    self.assertAlmostEqual(actual, expected, places=5)
                self.assertEqual(src.read_bytes(), raw)

    def test_depth_weights(self):
        for bad in (True, -1, 0, float("inf"), float("nan"), "0.1"):
            with self.assertRaisesRegex(ValueError, "weight"):
                train_options({"depth_weight": bad})
        self.assertEqual(train_options({"depth_weight": 2})["depth_weight"], 2)

    def test_session_discovery_is_scoped_to_processed_scans(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session = root / "session"
            session.mkdir()
            (session / "points.bin").touch()
            self.assertIsNone(scan_session(root / "dataset"))
            (root / "process.json").touch()
            self.assertEqual(scan_session(root / "dataset"), session)
            self.assertIsNone(scan_session(root / "other"))


@unittest.skipUnless(all(importlib.util.find_spec(n) for n in ("numpy", "scipy", "open3d", "PIL")),
                     "install the mesh extra")
class BeamTests(unittest.TestCase):
    def test_integer_times_moving_rotated_mount_and_gaps(self):
        import numpy as np
        from splatrig.visibility import world_beams

        t = 1_750_000_000_000_000_000
        q = math.sqrt(.5)
        poses = [Pose.identity(), Pose((0, 1, 0), (-q, 0, 0, -q))]
        track = Trajectory([dict(timestamp_ns=t+10*i, **p.to_dict())
                            for i, p in enumerate(poses)])
        samples = np.array([t, t+1, t+5, t+10])
        mount = Pose((.2, .3, .1), (q, 0, q, 0))
        origins, ends = world_beams(track, mount, samples, np.array([[0., 0., 1.]]*4))
        for i, ns in enumerate(samples):
            expected = track.at(int(ns)).compose(mount)
            np.testing.assert_allclose(origins[i], expected.translation, atol=1e-12)
            np.testing.assert_allclose(ends[i], expected.transform((0, 0, 1)), atol=1e-12)
        np.testing.assert_allclose(ends[0], (1.2, .3, .1), atol=1e-12)
        track.max_gap_ns = 9
        for invalid in [t-1, t+5, t+11]:
            with self.assertRaises(ValueError):
                world_beams(track, mount, np.array([invalid]), np.ones((1, 3)))

    def test_crossing_beams_reject_transient_not_repeated_wall(self):
        import numpy as np
        from splatrig.visibility import Visibility, WINDOW_NS

        origins = np.zeros((5, 3), np.float32)
        ends = np.array([[1., 0., 0.]] + [[2., 0., 0.]]*4, np.float32)
        origins[:, 1] = np.linspace(0, .02, 5)
        vis = Visibility(origins, ends, np.arange(5)*WINDOW_NS, .03)
        self.assertEqual(vis.keep.tolist(), [False, True, True, True, True])
        self.assertEqual(vis.reliable(ends).tolist(), vis.keep.tolist())
        single = Visibility(origins, ends, np.arange(5), .03)
        self.assertTrue(single.keep.all())
        with patch("splatrig.visibility.MAX_CELLS", 2), self.assertRaisesRegex(ValueError, "budget"):
            Visibility(origins, ends, np.arange(5), .03)

    def test_noisy_sheet_is_thinned_and_structure_is_left_alone(self):
        import numpy as np
        from splatrig.surfaces import adaptive_samples, bins, smooth_sheets

        rng = np.random.default_rng(7)
        voxel = .03
        floor = np.column_stack((rng.uniform(-.6, .6, (60000, 2)), rng.normal(0, .012, 60000)))
        rod = np.column_stack((rng.uniform(-.012, .012, (4000, 2)), rng.uniform(.05, .4, 4000)))
        weak = np.array([[.3, .3, .045], [-.3, .2, -.05], [.2, -.35, .05]])
        # Just above the floor: a few returns are noise, as many as the floor has are a thing.
        few = (.315, -.315, .045) + rng.uniform(-.004, .004, (8, 3))
        thing = (-.315, -.315, .045) + rng.uniform(-.004, .004, (60, 3))
        means, _, _, count = bins(np.vstack((floor, rod, weak, few, thing)), voxel)
        on, stray, moved = smooth_sheets(means, count, voxel)
        cell = lambda point: np.linalg.norm(means - point, axis=1).argmin()
        self.assertEqual((count[cell(few.mean(axis=0))], count[cell(thing.mean(axis=0))]), (8, 60))
        self.assertTrue(stray[cell(few.mean(axis=0))])
        self.assertFalse((on | stray)[cell(thing.mean(axis=0))])
        inner = (np.abs(means[:, :2]).max(axis=1) < .45) & (np.hypot(*means[:, :2].T) > .2)
        low = inner & (np.abs(means[:, 2]) < .02)
        self.assertGreater(on[low].mean(), .97)
        self.assertGreater(means[low, 2].std(), .006)
        self.assertLess(moved[on & inner, 2].std(), .003)
        self.assertFalse((on & stray).any())
        for point in weak:
            self.assertTrue(stray[np.linalg.norm(means - point, axis=1).argmin()])
        tall = (np.abs(means[:, :2]).max(axis=1) < .02) & (means[:, 2] > .06)
        self.assertGreater(tall.sum(), 8)
        self.assertFalse((on | stray)[tall].any())

        # Two exact planes meeting at a right angle: nothing moves and the edge stays sharp.
        a, b = np.meshgrid(np.arange(-.3, .3, .006), np.arange(0, .3, .006))
        corner = np.vstack((np.column_stack((a.ravel(), b.ravel(), 0*a.ravel())),
                            np.column_stack((a.ravel(), 0*a.ravel(), b.ravel()))))
        means, _, _, count = bins(corner + .0005, voxel)
        on, stray, moved = smooth_sheets(means, count, voxel)
        middle = np.abs(means[:, 0]) < .15
        edge = middle & (means[:, 1] < .03) & (means[:, 2] < .03)
        face = middle & (means[:, 1] > .15) & (means[:, 1] < .2)
        self.assertFalse(stray[edge].any())
        self.assertLess(np.abs(moved[edge] - means[edge]).max(), .001)
        self.assertTrue(on[face].all())
        self.assertLess(np.abs(moved[face] - means[face]).max(), 1e-6)

        # A noisy floor runs up to a noisy wall: it is thinned next to the wall as well,
        # and the wall above it stays where it is.
        ground = np.column_stack((rng.uniform(-.6, .3, 45000), rng.uniform(-.6, .6, 45000),
                                  rng.normal(0, .01, 45000)))
        wall = np.column_stack((rng.normal(.3, .01, 30000), rng.uniform(-.6, .6, 30000),
                                rng.uniform(0, .6, 30000)))
        means, _, _, count = bins(np.vstack((ground, wall)), voxel)
        on, stray, moved = smooth_sheets(means, count, voxel)
        along = np.abs(means[:, 1]) < .4
        beside = along & (means[:, 0] > .2) & (means[:, 0] < .27) & (np.abs(means[:, 2]) < .02)
        self.assertGreater(beside.sum(), 50)
        self.assertGreater(on[beside].mean(), .9)
        self.assertLess(np.abs(moved[on & beside, 2]).max(), .008)
        upright = along & (np.abs(means[:, 0] - .3) < .02) & (means[:, 2] > .09) & (means[:, 2] < .5)
        self.assertGreater(upright.sum(), 200)
        self.assertFalse(stray[upright].any())
        self.assertLess(np.abs(moved[upright, 2] - means[upright, 2]).max(), .004)

        class Seen:
            windows = 2
            keep = np.ones(len(floor), bool)

            def reliable(self, xyz):
                return np.ones(len(xyz), bool)

            def stats(self):
                return {}

        points, eyes, good, stats = adaptive_samples(floor + (0, 0, 1.), floor, Seen(), voxel)
        self.assertEqual(len(points), len(eyes))
        self.assertEqual(stats["fine_samples"], 0)
        self.assertGreater(stats["sheet_cells"], 1.3 * stats["sheet_samples"])
        self.assertLess(len(points), 1.25 * 40 * 40)
        centre = np.abs(points[:, :2]).max(axis=1) < .5
        self.assertLess(points[centre, 2].std(), .004)
        self.assertEqual(stats["trusted_samples"], int(good.sum()))

    def test_fills_only_inner_loop_and_excludes_patch_from_depth(self):
        import numpy as np
        import open3d as o3d
        from scipy.spatial import cKDTree
        from splatrig.surfaces import repair, supported_faces

        vertices = [[x*r, y*r, 0.] for r in (.6, .02)
                    for x, y in ((-1,-1), (1,-1), (1,1), (-1,1))]
        triangles = []
        for i in range(4):
            j = (i+1) % 4
            triangles.extend(((i, j, j+4), (j+4, i+4, i)))
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),
                                         o3d.utility.Vector3iVector(triangles))
        tree = cKDTree(vertices)
        info = repair(mesh, tree, .03)
        self.assertEqual(info["filled_holes"], 1)
        self.assertEqual(info["boundary_edges"], 4)
        self.assertEqual(info["patch_triangles"], 4)
        self.assertFalse(supported_faces(mesh, tree, 1., 4)[-4:].any())
        self.assertEqual(repair(mesh, tree, .03)["filled_holes"], 0)

    def test_surface_only_publish_and_revision_guard(self):
        with tempfile.TemporaryDirectory() as tmp:
            root, output = Path(tmp)/"session", Path(tmp)/"mesh"
            root.mkdir()
            write_json(root/"capture-meta.json",
                       dict(schema_version=1, source="synthetic", pose_revision=2, units="meters",
                            world_up="+Z", point_frame="lidar", trajectory_status="final",
                            camera_convention="opencv"))
            write_json(root/"rig.json", dict(status="uncalibrated",
                                              T_rig_lidar=Pose.identity().to_dict()))
            write_json(root/"clock.json", dict(camera_anchor_ns=0, reference_anchor_ns=0,
                                                rate=1., status="provisional"))
            poses = [dict(timestamp_ns=i*500_000_000, revision=2, **Pose.identity().to_dict())
                     for i in range(3)]
            write_jsonl(root/"trajectory.jsonl", poses)
            with PointLogWriter(root/"points.bin", {}) as log:
                for pose in poses:
                    for i in range(-18, 19):
                        for j in range(-18, 19):
                            log.write(pose["timestamp_ns"], 2, i*.04, j*.04)
            stats = build_surface(root, output, poisson_depth=6, voxel=.05)
            self.assertGreater(stats["triangles"], 50)
            self.assertTrue(stats["provisional"] and stats["synthetic"])
            self.assertEqual(stats["visibility"]["windows"], 3)
            self.assertTrue((output/"surface.ply").exists())
            self.assertEqual(json.loads((output/"surface-report.json").read_text())["pose_revision"], 2)
            optimized = build_surface(root, Path(tmp)/"optimized", poisson_depth=6,
                                      voxel=.05, optimize=True)
            self.assertTrue(optimized["optimization"]["fixed_poses"])
            self.assertEqual(optimized["pose_revision"], 2)
            self.assertEqual(optimized["optimization"]["rays"], 3*37*37)
            self.assertTrue(optimized["provisional"])
            poses[1]["revision"] = 1
            (root/"trajectory.jsonl").write_text("\n".join(map(json.dumps, poses)))
            with self.assertRaisesRegex(ValueError, "revision"):
                build_surface(root, Path(tmp)/"bad")
            self.assertFalse((Path(tmp)/"bad").exists())


if __name__ == "__main__":
    unittest.main()
