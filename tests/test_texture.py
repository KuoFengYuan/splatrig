# SPDX-License-Identifier: MIT
"""Texturing input and the single texture image; texrecon itself is optional."""

import importlib.util
import math
import os
import stat
import sys
import tempfile
import unittest
from pathlib import Path

from splatrig.geometry import Pose
from splatrig.session import read_json, write_json, write_jsonl
from splatrig.texture import TEXRECON, cam_text, pack, read_materials, texrecon_program

IMAGING = all(importlib.util.find_spec(name) for name in ("numpy", "scipy", "PIL", "open3d"))

# Stands in for texrecon: one page per half of the faces, flat colours.
FAKE = r'''#!{python}
import sys
from pathlib import Path
from PIL import Image
scene, mesh, prefix = (Path(a) for a in sys.argv[-3:])
cams = sorted(scene.glob("*.cam"))
assert cams and all(any(c.with_suffix(e).is_file() for e in (".png", ".jpg")) for c in cams)
Image.new("RGB", (64, 32), (200, 40, 40)).save(f"{{prefix}}_material0000_map_Kd.png")
Image.new("RGB", (32, 32), (40, 40, 200)).save(f"{{prefix}}_material0001_map_Kd.png")
Path(f"{{prefix}}.mtl").write_text(
    "newmtl material0000\nmap_Kd page_material0000_map_Kd.png\n"
    "newmtl material0001\nmap_Kd page_material0001_map_Kd.png\n")
Path(f"{{prefix}}.obj").write_text(
    "mtllib page.mtl\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
    "vt 0.25 0.25\nvt 0.75 0.25\nvt 0.75 0.75\nvt 0.1 0.1\nvt 0.9 0.9\nvt 0.1 0.9\n"
    "vn 0 0 1\nusemtl material0000\nf 1/1/1 2/2/1 3/3/1\n"
    "usemtl material0001\nf 1/4/1 3/5/1 4/6/1\n")
print(len(cams), "views")
'''


class FormatTests(unittest.TestCase):
    def test_cam_file_maps_world_points_into_the_opencv_camera(self):
        half = math.sqrt(0.5)
        pose = Pose((1, 0, 0), (half, 0, half, 0))  # camera Z maps to world X
        first, second = cam_text(pose.to_dict(), (80, 60), (50., 60., 40., 30.)).splitlines()
        values = [float(v) for v in first.split()]
        t, rows = values[:3], [values[3:6], values[6:9], values[9:12]]
        for world in ((3., 0., 0.), (2., .5, -.25)):
            camera = [sum(r * x for r, x in zip(row, world)) + shift
                      for row, shift in zip(rows, t)]
            expected = pose.inverse().transform(world)
            for a, b in zip(camera, expected):
                self.assertAlmostEqual(a, b, places=12)
        self.assertAlmostEqual(pose.inverse().transform((3., 0., 0.))[2], 2.)
        self.assertEqual([float(v) for v in second.split()],
                         [50 / 80, 0., 0., 60 / 50, .5, .5])

    def test_pages_keep_apart_inside_the_limit(self):
        sizes = {"a": (4096, 4096), "b": (4096, 2048), "c": (1024, 4096), "d": (512, 256),
                 "e": (8192, 8192)}
        for limit in (65535, 8192, 1000):
            boxes, (width, height), scale = pack(sizes, limit)
            self.assertLessEqual(max(width, height), limit)
            self.assertLessEqual(scale, 1.)
            for key, (x, y, w, h) in boxes.items():
                self.assertTrue(0 <= x and x + w <= width and 0 <= y and y + h <= height)
                self.assertAlmostEqual(w / sizes[key][0], scale, delta=2 / sizes[key][0] + 1e-9)
                for other, (ox, oy, ow, oh) in boxes.items():
                    self.assertTrue(other == key or x + w <= ox or ox + ow <= x
                                    or y + h <= oy or oy + oh <= y, (key, other))
        boxes, size, scale = pack({"only": (300, 200)}, 16384)
        self.assertEqual((boxes, size, scale), ({"only": (0, 0, 300, 200)}, (300, 200), 1.))

    def test_program_from_the_environment_then_the_path(self):
        self.assertEqual(texrecon_program({TEXRECON: "/opt/texrecon"}, lambda name: "x"),
                         "/opt/texrecon")
        self.assertEqual(texrecon_program({}, lambda name: f"/bin/{name}"), "/bin/texrecon")
        self.assertIsNone(texrecon_program({}, lambda name: None))


@unittest.skipUnless(IMAGING, "install the mesh extra")
class TextureTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        import open3d as o3d
        from PIL import Image

        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.dataset = self.base / "scan/dataset"
        (self.dataset / "sparse/0").mkdir(parents=True)
        (self.dataset / "images").mkdir()
        (self.dataset / "masks").mkdir()
        (self.dataset / "sparse/0/cameras.txt").write_text("1 PINHOLE 96 64 80 80 48 32\n")
        write_json(self.dataset / "report.json", {"pose_revision": 3, "provisional": True,
                                                  "synthetic": True})
        # Two cameras 2 m above the plane z = 0, looking straight down at it.
        down = (0., 1., 0., 0.)
        self.poses = [Pose((x, 0., 2.), down) for x in (-.3, .3)]
        records = []
        for number, pose in enumerate(self.poses, 1):
            v, u = np.mgrid[0:64, 0:96] + .5
            x = pose.translation[0] + (u - 48) / 80 * 2
            y = pose.translation[1] - (v - 32) / 80 * 2
            Image.fromarray(self.colour(x, y)).save(self.dataset / f"images/{number:08d}.png")
            records.append({"id": number, "camera_id": 1, "capture_id": number,
                            "image_path": f"images/{number:08d}.png", "pose_revision": 3,
                            "T_world_camera": pose.to_dict()})
        write_jsonl(self.dataset / "image-poses.jsonl", records)
        mask = np.full((64, 96), 255, np.uint8)
        mask[20:30, 40:50] = 0  # away from every border
        mask[50:, :12] = 0
        Image.fromarray(mask).save(self.dataset / "masks/00000001.png")
        grid = np.linspace(-.6, .6, 13)
        vertices = [(x, y, 0.) for y in grid for x in grid]
        faces = []
        for j in range(12):
            for i in range(12):
                a = j * 13 + i
                faces += [(a, a + 1, a + 14), (a, a + 14, a + 13)]  # normals toward +Z
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),
                                         o3d.utility.Vector3iVector(faces))
        (self.base / "scan/mesh").mkdir()
        o3d.io.write_triangle_mesh(str(self.base / "scan/mesh/surface.ply"), mesh)
        self.vertices, self.faces = np.array(vertices), np.array(faces)

    @staticmethod
    def colour(x, y):
        """A smooth pattern over the plane with a hard change of colour at x = 0."""
        import numpy as np
        return np.stack((np.where(x < 0, 60, 200) + 20 * np.sin(9 * y),
                         110 + 60 * np.sin(7 * x + 2 * y),
                         130 + 60 * np.cos(5 * y)), axis=-1).astype(np.uint8)

    def fake(self):
        program = self.base / "texrecon"
        program.write_text(FAKE.format(python=sys.executable))
        program.chmod(program.stat().st_mode | stat.S_IXUSR)
        return str(program)

    def test_masked_pixels_are_black_and_reached_from_the_corners(self):
        import numpy as np
        from splatrig.texture import blacked_out

        rng = np.random.default_rng(3)
        image = rng.integers(1, 255, (64, 96, 3), dtype=np.uint8)
        image[5, 60] = 0  # a photo's own black pixel must not become a hole
        ignore = np.zeros((64, 96), bool)
        ignore[20:30, 40:50] = True
        ignore[50:, :12] = True
        ignore[33, 70] = True
        result = blacked_out(image, ignore)
        black = result.sum(axis=2) == 0
        self.assertTrue(black[ignore].all())
        self.assertFalse(black[5, 60])
        self.assertTrue((result[~black] == np.where(image.sum(axis=2, keepdims=True) == 0, 1,
                                                    image)[~black]).all())
        # What texrecon does: spread from the corners over black pixels, four ways.
        reached = np.zeros_like(black)
        stack = [(0, 0), (0, 95), (63, 0), (63, 95)]
        while stack:
            y, x = stack.pop()
            if 0 <= y < 64 and 0 <= x < 96 and black[y, x] and not reached[y, x]:
                reached[y, x] = True
                stack += [(y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)]
        self.assertTrue((reached == black).all())
        self.assertLess((black & ~ignore).sum(), 2 * (64 + 96) + 3 * 2 * 40)

    def test_one_image_holds_every_page_where_the_coordinates_point(self):
        import numpy as np
        from PIL import Image
        from splatrig.texture import texture_mesh

        report = texture_mesh(self.dataset, self.base / "scan/mesh", self.base / "scan/textured",
                              texrecon=self.fake(), keep_pages=True)
        out = self.base / "scan/textured"
        self.assertEqual(sorted(p.name for p in out.iterdir()),
                         ["mesh.jpg", "mesh.mtl", "mesh.obj", "pages", "texrecon.log",
                          "texture.json"])
        self.assertEqual(read_materials(out / "mesh.mtl"), {"scan": "mesh.jpg"})
        self.assertEqual(report["texture"]["pages"], 2)
        self.assertEqual((report["photos"], report["photos_with_masked_pixels"]), (2, 1))
        self.assertEqual((report["provisional"], report["pose_revision"]), (True, 3))
        self.assertEqual(read_json(out / "texture.json")["texture"], report["texture"])
        lines = (out / "mesh.obj").read_text().splitlines()
        self.assertEqual([line for line in lines if line.startswith(("mtllib", "usemtl"))],
                         ["mtllib mesh.mtl", "usemtl scan"])
        uv = [tuple(float(v) for v in line.split()[1:]) for line in lines if line[:3] == "vt "]
        image = np.asarray(Image.open(out / "mesh.jpg"))
        height, width = image.shape[:2]
        self.assertEqual((width, height), tuple(report["texture"]["image"]))
        for index, (u, v) in enumerate(uv):
            pixel = image[min(height - 1, int((1 - v) * height)), min(width - 1, int(u * width))]
            expected = (200, 40, 40) if index < 3 else (40, 40, 200)
            self.assertLess(np.abs(pixel.astype(int) - expected).max(), 12, (index, pixel))

        small = texture_mesh(self.dataset, self.base / "scan/mesh/surface.ply",
                             self.base / "scan/small", texrecon=self.fake(), limit=256)
        self.assertEqual(small["texture"]["page_scale"], 1.)
        self.assertFalse((self.base / "scan/small/pages").exists())

    def test_failures_publish_nothing(self):
        from splatrig.texture import texture_mesh

        out = self.base / "scan/textured"
        with self.assertRaisesRegex(ValueError, "texrecon is unavailable"):
            saved = os.environ.pop(TEXRECON, None)
            path, os.environ["PATH"] = os.environ["PATH"], ""
            try:
                texture_mesh(self.dataset, self.base / "scan/mesh", out)
            finally:
                os.environ["PATH"] = path
                if saved is not None:
                    os.environ[TEXRECON] = saved
        with self.assertRaisesRegex(ValueError, "No mesh"):
            texture_mesh(self.dataset, self.base / "scan/none", out, texrecon=self.fake())
        with self.assertRaisesRegex(ValueError, "dataset/ folder"):
            texture_mesh(self.base / "scan/mesh", self.base / "scan/mesh", out,
                         texrecon=self.fake())
        with self.assertRaisesRegex(ValueError, "outside"):
            texture_mesh(self.dataset, self.base / "scan/mesh", self.dataset / "textured",
                         texrecon=self.fake())
        with self.assertRaisesRegex(ValueError, "texrecon failed"):
            texture_mesh(self.dataset, self.base / "scan/mesh", out, texrecon="/bin/false")
        self.assertEqual(sorted(p.name for p in (self.base / "scan").iterdir()),
                         ["dataset", "mesh"])

    @unittest.skipUnless(texrecon_program(), "texrecon is not installed")
    def test_texrecon_puts_the_photos_colours_on_the_plane(self):
        import numpy as np
        from PIL import Image
        from splatrig.texture import texture_mesh

        report = texture_mesh(self.dataset, self.base / "scan/mesh", self.base / "scan/textured",
                              threads=1)
        out = self.base / "scan/textured"
        image = np.asarray(Image.open(out / "mesh.jpg")).astype(int)
        height, width = image.shape[:2]
        positions, uv, checked, errors = [], [], 0, []
        for line in (out / "mesh.obj").read_text().splitlines():
            parts = line.split()
            if line.startswith("v "):
                positions.append([float(v) for v in parts[1:4]])
            elif line.startswith("vt "):
                uv.append([float(v) for v in parts[1:3]])
            elif line.startswith("f "):
                corners = [[int(i) for i in corner.split("/")[:2]] for corner in parts[1:]]
                centre = np.mean([positions[v - 1] for v, _ in corners], axis=0)
                u, v = np.mean([uv[t - 1] for _, t in corners], axis=0)
                if np.abs(centre[:2]).max() > .5 or abs(centre[0]) < .06:
                    continue  # the rim, and the hard change of colour
                pixel = image[int((1 - v) * height), int(u * width)]
                errors.append(np.abs(pixel - self.colour(centre[0], centre[1])).max())
                checked += 1
        self.assertEqual(report["triangles"], 288)
        self.assertGreater(checked, 150)
        self.assertLess(np.median(errors), 12)
        self.assertLess(np.percentile(errors, 90), 40)


if __name__ == "__main__":
    unittest.main()
