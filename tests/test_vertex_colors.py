# SPDX-License-Identifier: MIT
"""Vertex colours of the mesh, taken from the dataset photos that see each vertex."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import tempfile
import unittest

from splatrig.depthmaps import build_surface, session_dataset
from splatrig.geometry import Pose
from splatrig.pointlog import PointLogWriter
from splatrig.session import read_json, write_json, write_jsonl

RED, BLUE, GREY = (200, 30, 30), (30, 30, 200), (128, 128, 128)
DOWN = (0., 1., 0., 0.)         # camera +Z towards world -Z, camera +X along world +X
AHEAD = (.5, -.5, .5, -.5)      # camera +Z towards world +X, camera +X along world -Y


def write_dataset(root, revision, photos):
    """photos: name -> (pose, 96 x 64 image array). One PINHOLE camera with f = 80."""
    from PIL import Image
    (root / "sparse/0").mkdir(parents=True)
    (root / "images").mkdir()
    (root / "sparse/0/cameras.txt").write_text("1 PINHOLE 96 64 80 80 48 32\n")
    write_json(root / "report.json", {"pose_revision": revision, "provisional": True,
                                      "synthetic": True})
    records = []
    for number, (name, (pose, pixels)) in enumerate(photos.items(), 1):
        Image.fromarray(pixels).save(root / "images" / name)
        records.append({"id": number, "camera_id": 1, "capture_id": number,
                        "image_path": f"images/{name}", "pose_revision": revision,
                        "T_world_camera": pose.to_dict()})
    write_jsonl(root / "image-poses.jsonl", records)


def halves():
    """Red where the camera's u is under 48, blue beyond."""
    import numpy as np
    pixels = np.empty((64, 96, 3), np.uint8)
    pixels[:, :48], pixels[:, 48:] = RED, BLUE
    return pixels


@unittest.skipUnless(all(importlib.util.find_spec(n) for n in ("numpy", "scipy", "open3d", "PIL")),
                     "needs the mesh extra")
class PaintTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        import open3d as o3d

        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        # The plane z = 0 over +-0.6 m facing +Z, and a 0.2 m plate 0.5 m above it at x = 0.3.
        grid = np.linspace(-.6, .6, 25)
        vertices = [(x, y, 0.) for y in grid for x in grid]
        faces = []
        for j in range(24):
            for i in range(24):
                a = j * 25 + i
                faces += [(a, a + 1, a + 26), (a, a + 26, a + 25)]
        plate = len(vertices)
        vertices += [(.2, -.1, .5), (.4, -.1, .5), (.4, .1, .5), (.2, .1, .5)]
        faces += [(plate, plate + 1, plate + 2), (plate, plate + 2, plate + 3)]
        self.xyz = np.array(vertices)
        self.mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),
                                              o3d.utility.Vector3iVector(faces))

    def colours(self, photos, revision=3, masks=None):
        import numpy as np
        from PIL import Image
        from splatrig.meshdepth import paint

        dataset = self.base / f"dataset-{len(list(self.base.iterdir()))}"
        write_dataset(dataset, 3, photos)
        for name, mask in (masks or {}).items():
            (dataset / "masks").mkdir(exist_ok=True)
            Image.fromarray(mask).save(dataset / "masks" / name)
        normals = np.asarray(self.mesh.vertex_normals).copy()
        stats = paint(self.mesh, dataset, revision)
        self.assertEqual(np.asarray(self.mesh.vertex_normals).tolist(), normals.tolist())
        return stats, np.rint(np.asarray(self.mesh.vertex_colors) * 255).astype(int)

    def test_vertices_take_the_photo_colour_and_hidden_ones_stay_grey(self):
        import numpy as np
        stats, rgb = self.colours({"a.png": (Pose((0., 0., 2.), DOWN), halves())})
        x, y, z = self.xyz.T
        floor = z == 0
        self.assertTrue((rgb[floor & (x < -.05)] == RED).all())
        # The plate hides the floor under it; from 2 m up its shadow is a third wider.
        shadow = floor & (np.abs(x - .4) < .1) & (np.abs(y) < .1)
        self.assertTrue((rgb[shadow] == GREY).all())
        self.assertTrue((rgb[~floor] == BLUE).all())
        self.assertTrue((rgb[floor & (x > .05) & ~((np.abs(x - .4) < .17) & (np.abs(y) < .17))]
                         == BLUE).all())
        self.assertEqual(stats["photos"], 1)
        self.assertEqual(stats["uncolored_vertices"], int((rgb == GREY).all(axis=1).sum()))
        self.assertEqual(stats["colored_vertices"] + stats["uncolored_vertices"], len(rgb))
        self.assertGreaterEqual(stats["uncolored_vertices"], int(shadow.sum()))

    def test_masked_pixels_and_the_back_of_the_surface_give_no_colour(self):
        import numpy as np
        mask = np.full((64, 96), 255, np.uint8)
        mask[:, :48] = 0
        stats, rgb = self.colours({"a.png": (Pose((0., 0., 2.), DOWN), halves())},
                                  masks={"a.png": mask})
        x = self.xyz[:, 0]
        self.assertTrue((rgb[x < -.05] == GREY).all())
        self.assertTrue((rgb[(x > .05) & (self.xyz[:, 2] > 0)] == BLUE).all())
        # From under the plane, looking up: only backs of faces are in view.
        up = Pose((0., 0., -2.), (1., 0., 0., 0.))
        stats, rgb = self.colours({"b.png": (up, halves())})
        self.assertEqual(stats["colored_vertices"], 0)
        self.assertTrue((rgb == GREY).all())

    def test_two_photos_blend_and_another_pose_revision_is_refused(self):
        import numpy as np
        flat = np.empty((64, 96, 3), np.uint8)
        flat[:] = BLUE
        near, far = Pose((-.3, 0., 1.), DOWN), Pose((-.3, 0., 2.), DOWN)
        stats, rgb = self.colours({"a.png": (near, halves()), "b.png": (far, flat)})
        left = (self.xyz[:, 0] < -.35) & (np.abs(self.xyz[:, 1]) < .3)
        # Red from 1 m and blue from 2 m, each weighted by cosine over distance squared:
        # straight below the cameras the nearer photo counts four times as much.
        aside = np.linalg.norm(self.xyz[left, :2] - (-.3, 0.), axis=1)
        red = 1 / (1 + aside**2)**1.5
        red = (red / (red + 2 / (4 + aside**2)**1.5))[:, None]
        self.assertTrue(.75 < red.min() and red.max() < .8)
        self.assertTrue((np.abs(rgb[left] - (red * RED + (1 - red) * BLUE)) <= 1).all())
        with self.assertRaisesRegex(ValueError, "revision"):
            self.colours({"a.png": (near, halves())}, revision=4)


@unittest.skipUnless(all(importlib.util.find_spec(n) for n in ("numpy", "scipy", "open3d", "PIL")),
                     "needs the mesh extra")
class SurfaceColourTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.scan = Path(temp.name) / "scan"
        root = self.scan / "session"
        root.mkdir(parents=True)
        write_json(root / "capture-meta.json",
                   dict(schema_version=1, source="synthetic", pose_revision=2, units="meters",
                        world_up="+Z", point_frame="lidar", trajectory_status="final",
                        camera_convention="opencv"))
        write_json(root / "rig.json", dict(status="uncalibrated",
                                           T_rig_lidar=Pose.identity().to_dict()))
        write_json(root / "clock.json", dict(camera_anchor_ns=0, reference_anchor_ns=0,
                                             rate=1., status="provisional"))
        poses = [dict(timestamp_ns=i * 500_000_000, revision=2, **Pose.identity().to_dict())
                 for i in range(3)]
        write_jsonl(root / "trajectory.jsonl", poses)
        # A wall 2 m ahead of the sensor, 1.44 m on a side.
        with PointLogWriter(root / "points.bin", {}) as log:
            for pose in poses:
                for i in range(-18, 19):
                    for j in range(-18, 19):
                        log.write(pose["timestamp_ns"], 2, i * .04, j * .04)

    def colours(self, folder):
        import numpy as np
        import open3d as o3d
        mesh = o3d.io.read_triangle_mesh(str(folder / "surface.ply"))
        return np.asarray(mesh.vertices), np.rint(np.asarray(mesh.vertex_colors) * 255).astype(int)

    def test_the_dataset_beside_the_session_colours_the_mesh_by_default(self):
        self.assertIsNone(session_dataset(self.scan / "session"))
        plain = build_surface(self.scan / "session", self.scan / "plain", poisson_depth=6, voxel=.05)
        self.assertIsNone(plain["colors"])
        self.assertEqual(len(self.colours(self.scan / "plain")[1]), 0)

        write_json(self.scan / "process.json", {})
        write_dataset(self.scan / "dataset", 2,
                      {"a.png": (Pose((0., 0., 0.), AHEAD), halves())})
        self.assertEqual(session_dataset(self.scan / "session"), self.scan / "dataset")
        stats = build_surface(self.scan / "session", self.scan / "mesh", poisson_depth=6, voxel=.05)
        xyz, rgb = self.colours(self.scan / "mesh")
        self.assertEqual(stats["colors"]["photos"], 1)
        self.assertEqual(stats["colors"]["colored_vertices"] + stats["colors"]["uncolored_vertices"],
                         len(xyz))
        self.assertEqual(read_json(self.scan / "mesh/surface-report.json")["colors"], stats["colors"])
        # The photo's left half is world +Y. Its top and bottom edges are 0.8 m from the centre.
        seen = np_abs(xyz[:, 2]) < .7
        self.assertTrue((rgb[seen & (xyz[:, 1] > .1)] == RED).all())
        self.assertTrue((rgb[seen & (xyz[:, 1] < -.1)] == BLUE).all())
        self.assertGreater(int((seen & (xyz[:, 1] > .1)).sum()), 20)

        off = build_surface(self.scan / "session", self.scan / "off", poisson_depth=6, voxel=.05,
                            colors=False)
        self.assertIsNone(off["colors"])
        self.assertEqual(len(self.colours(self.scan / "off")[1]), 0)

    def test_a_named_dataset_must_fit_the_session(self):
        other = self.scan.parent / "photos"
        write_dataset(other, 1, {"a.png": (Pose((0., 0., 0.), AHEAD), halves())})
        with self.assertRaisesRegex(ValueError, "revision"):
            build_surface(self.scan / "session", self.scan / "bad", poisson_depth=6, voxel=.05,
                          dataset=other)
        self.assertFalse((self.scan / "bad").exists())
        with self.assertRaisesRegex(ValueError, "vertex colours"):
            build_surface(self.scan / "session", self.scan / "bad", dataset=other, colors=False)
        with self.assertRaisesRegex(ValueError, "not a SplatRig dataset"):
            build_surface(self.scan / "session", self.scan / "bad", dataset=self.scan / "none")


def np_abs(values):
    import numpy as np
    return np.abs(values)


if __name__ == "__main__":
    unittest.main()
