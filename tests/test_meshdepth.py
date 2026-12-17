# SPDX-License-Identifier: MIT
"""Analytic pose checks and optional CPU geometry integration."""

import csv
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from splatrig.alignment import check_alignment
from splatrig.depthmaps import add_depth, read_png16
from splatrig.export import write_ply
from splatrig.geometry import Pose
from splatrig.refine import refine_dataset
from splatrig.session import write_json, write_jsonl


class Dataset(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.dataset, self.out = self.base / "dataset", self.base / "output"
        sparse = self.dataset / "sparse/0"
        sparse.mkdir(parents=True)
        (sparse / "cameras.txt").write_text("1 PINHOLE 80 60 50 60 40 30\n")
        write_json(self.dataset / "report.json", {"pose_revision": 2, "provisional": True,
                   "voxel_size_m": 0.05, "clock": {"status": "provisional"}})
        half = math.sqrt(0.5)
        self.pose = Pose((1, 0, 0), (half, 0, half, 0))  # camera Z maps to world X
        self.record = {"image_path": "images/one.png", "T_world_camera": self.pose.to_dict(),
                       "camera_id": 1, "pose_revision": 2}
        write_jsonl(self.dataset / "image-poses.jsonl", [self.record])


class AlignmentTests(Dataset):
    def check(self, row):
        landmarks = self.base / "points.csv"
        landmarks.write_text("image,x_m,y_m,z_m,u_px,v_px\n" + row)
        return check_alignment(self.dataset, landmarks, self.out)

    def test_independent_pixels_in_rotated_camera(self):
        # World (3,.2,-.4) maps to camera (.4,.2,2), hence pixel (50,36).
        report = self.check("one.png,3,.2,-.4,47,40\none.png,3,0,0,40,30\n")
        self.assertAlmostEqual(report["mean_px"], 2.5)
        self.assertAlmostEqual(report["rmse_px"], math.sqrt(12.5))
        self.assertAlmostEqual(report["cameras"]["1"]["bias_v_px"], -2)
        self.assertTrue(report["provisional"])
        self.assertEqual(report["clock_status"], "provisional")
        with (self.out / "residuals.csv").open() as stream:
            self.assertAlmostEqual(float(next(csv.DictReader(stream))["du_px"]), 3)
        with self.assertRaisesRegex(ValueError, "already exists"):
            self.check("one.png,3,0,0,40,30\n")

    def test_invalid_checks_never_publish(self):
        for row in ("", "other.png,3,0,0,1,1", "one.png,-1,0,0,1,1",
                    "one.png,2,0,0,80,20", "one.png,nan,0,0,0,0"):
            with self.assertRaises(ValueError):
                self.check(row)
            self.assertFalse(self.out.exists())
        (self.dataset / "image-poses.jsonl").write_text(json.dumps(
            {**self.record, "pose_revision": 1}))
        with self.assertRaisesRegex(ValueError, "revision"):
            self.check("one.png,3,0,0,40,30")

    def test_failures_leave_source_and_output_intact(self):
        write_ply(self.dataset / "points.ply", [])
        before = list(self.dataset.rglob("*"))
        with self.assertRaisesRegex(ValueError, "Poisson depth"):
            add_depth(self.dataset, self.out, mesh=True, poisson_depth=20)
        with patch.dict("os.environ", {"SPLATRIG_MESH_PYTHON": str(self.base / "missing")}):
            with self.assertRaises(OSError):
                add_depth(self.dataset, self.out, mesh=True)
        self.assertEqual(list(self.dataset.rglob("*")), before)
        self.assertFalse(self.out.exists())

    def test_refinement_regenerates_depth_in_the_copy(self):
        write_ply(self.dataset / "points.ply", [(3., 0., 0., 0, 0, 0)])
        (self.dataset / "depths").mkdir()
        source = self.dataset / "depths/one.png"
        source.write_bytes(b"original depth")
        with patch("splatrig.refine.refine_poses", return_value={"refined": True}):
            result = refine_dataset(self.dataset, self.out)
        self.assertEqual(result["depth"]["depth_maps"], 1)
        self.assertEqual(source.read_bytes(), b"original depth")
        self.assertEqual(read_png16((self.out / "depths/one.png").read_bytes())[2][30][40], 2000)


@unittest.skipUnless(all(importlib.util.find_spec(name) for name in
                         ("numpy", "open3d", "scipy", "PIL")), "install the mesh extra")
class MeshTests(Dataset):
    def test_camera_z_first_hit_and_unsupported_foreground(self):
        import numpy as np
        import open3d as o3d
        from scipy.spatial import cKDTree
        from splatrig.meshdepth import discontinuities, make_scene, ray_depth

        # Rotated camera at (1,0,0), wall at x=4 and a foreground plate at x=2.
        wall = o3d.geometry.TriangleMesh.create_box(.1, 8, 8).translate((4, -4, -4))
        plate = o3d.geometry.TriangleMesh.create_box(.1, 1, .6).translate((2, -.5, -.3))
        scene = make_scene(wall + plate)
        tree = cKDTree([(4, 0, -2.4), (4, 0, 0)])
        z, support = ray_depth(scene, tree, self.pose, (9, 5), (5, 4, 4.5, 2.5), .05)
        self.assertAlmostEqual(z[2, 4], 1, places=5)
        self.assertFalse(support[2, 4])  # do not fall through to the supported wall
        self.assertAlmostEqual(z[2, 8], 3, places=5)  # off axis, Euclidean length is 3.84
        self.assertTrue(support[2, 8])
        self.assertTrue(np.array_equal(discontinuities(np.array([[2., 2., 0., 3., 3.]]), .05),
                                       [[False, True, True, True, False]]))

    def test_reconstruction_depth_mask_and_metadata(self):
        import numpy as np
        from PIL import Image

        points = [(3, i*.05, j*.05, 0, 0, 0) for i in range(-30, 31)
                  for j in range(-40, 41)]
        write_ply(self.dataset / "points.ply", points + [(100, 3, 2, 0, 0, 0)])
        (self.dataset / "masks").mkdir()
        mask = np.full((60, 80), 255, dtype=np.uint8)
        mask[:, :20] = 0
        Image.fromarray(mask).save(self.dataset / "masks/one.png")
        report = add_depth(self.dataset, self.out, mesh=True, poisson_depth=6)
        self.assertEqual(report["input_points"] - report["kept_points"], 1)
        self.assertEqual((report["pose_revision"], report["depth_maps"]), (2, 1))
        self.assertTrue(report["provisional"])
        self.assertTrue((self.out / "surface.ply").is_file())
        with Image.open(self.out / "depths/one.png") as data:
            z = np.array(data)
        with Image.open(self.out / "depth-confidence/one.png") as data:
            confidence = np.array(data)
        self.assertEqual(z.shape, (60, 80))
        self.assertEqual(read_png16((self.out / "depths/one.png").read_bytes())[2], z.tolist())
        self.assertLess(abs(int(z[30, 40]) - 2000), 10)
        self.assertTrue(np.array_equal(confidence, (z > 0) * 255))
        self.assertFalse(np.any(z[:, :20]))
        self.assertFalse((self.dataset / "depths").exists())
        saved = json.loads((self.out / "depth-report.json").read_text())
        self.assertAlmostEqual(saved["views"][0]["valid_fraction"], (z > 0).mean())
        self.assertGreater(saved["views"][0]["hit_fraction"], (z > 0).mean())


if __name__ == "__main__":
    unittest.main()
