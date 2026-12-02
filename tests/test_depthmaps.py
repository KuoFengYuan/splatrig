# SPDX-License-Identifier: MIT
"""LiDAR depth maps for dataset images."""
import json
import math
from pathlib import Path
import tempfile
import unittest

from splatrig.depthmaps import (add_depth, png16_bytes, read_png16, render_depth,
                                write_depth_maps)
from splatrig.export import write_ply
from splatrig.geometry import Pose

PARAMS = (50.0, 50.0, 40.0, 30.0)  # 80 x 60 pinhole
SIZE = (80, 60)


def wall(distance, step=0.03, half=3.0):
    """A wall facing the camera at +Z = distance (camera = world here)."""
    n = int(half / step)
    return [(i * step, j * step, distance) for i in range(-n, n + 1) for j in range(-n, n + 1)]


class DepthTests(unittest.TestCase):
    def test_png16_round_trip(self):
        rows = [[0, 1, 65535], [1000, 2000, 3000]]
        self.assertEqual(read_png16(png16_bytes(3, 2, rows)), (3, 2, rows))
        with self.assertRaises(ValueError):
            png16_bytes(3, 2, [[0, 1, 2]])

    def test_wall_depth_fills_the_view_and_the_nearer_surface_wins(self):
        w, h, depth = render_depth(wall(2.0), Pose.identity(), SIZE, PARAMS, scale=2)
        self.assertEqual((w, h, len(depth)), (40, 30, 1200))
        covered = [d for d in depth if d > 0]
        self.assertGreater(len(covered) / len(depth), 0.95)
        self.assertTrue(all(abs(d - 2.0) < 1e-6 for d in covered))
        # A small box at 1 m in front of the wall, upper left of the image.
        box = [(x / 100 - 0.30, y / 100 - 0.25, 1.0) for x in range(10) for y in range(10)]
        _, _, depth = render_depth(wall(2.0) + box, Pose.identity(), SIZE, PARAMS, scale=2)
        u, v = round(50 * -0.25 / 1.0 / 2 + 20), round(50 * -0.2 / 1.0 / 2 + 15)
        self.assertAlmostEqual(depth[v * 40 + u], 1.0)
        self.assertAlmostEqual(depth[29 * 40 + 39], 2.0)

    def test_points_behind_or_outside_the_camera_leave_zero(self):
        behind = [(0.0, 0.0, -2.0), (0.0, 0.0, 0.1), (50.0, 0.0, 1.0)]
        _, _, depth = render_depth(behind, Pose.identity(), SIZE, PARAMS, scale=2)
        self.assertEqual(set(depth), {0.0})

    def test_camera_pose_is_applied(self):
        # Camera 1 m along world +X, looking along world +X (camera +Z): a wall at x = 3.
        half = math.sqrt(0.5)
        pose = Pose((1.0, 0.0, 0.0), (half, 0.0, half, 0.0))  # +90 deg about Y: z -> x
        points = [(3.0, y * 0.03, z * 0.03) for y in range(-60, 61) for z in range(-60, 61)]
        _, _, depth = render_depth(points, pose, SIZE, PARAMS, scale=2)
        self.assertAlmostEqual(depth[15 * 40 + 20], 2.0, places=6)

    def test_dataset_maps_and_add_depth_leave_the_source_unchanged(self):
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary) / "dataset"
            (source / "sparse/0").mkdir(parents=True)
            (source / "images").mkdir()
            (source / "images/00000001.png").write_bytes(b"image")
            (source / "sparse/0/cameras.txt").write_text(
                "# comment\n1 PINHOLE 80 60 50 50 40 30\n")
            (source / "report.json").write_text(json.dumps({"voxel_size_m": 0.03}))
            (source / "image-poses.jsonl").write_text(json.dumps(
                {"camera_id": 1, "image_path": "images/00000001.png",
                 "T_world_camera": Pose.identity().to_dict()}) + "\n")
            write_ply(source / "points.ply", [(*p, 128, 128, 128) for p in wall(2.5)])
            before = sorted(str(p.relative_to(source)) for p in source.rglob("*"))
            output = Path(temporary) / "with-depth"
            report = add_depth(source, output)
            self.assertEqual(sorted(str(p.relative_to(source)) for p in source.rglob("*")),
                             before)
            self.assertEqual((report["depth_maps"], report["source_dataset"]),
                             (1, str(source.resolve())))
            width, height, rows = read_png16((output / "depths/00000001.png").read_bytes())
            self.assertEqual((width, height), SIZE)
            self.assertEqual(rows[30][40], 2500)
            self.assertEqual((output / "images/00000001.png").read_bytes(), b"image")
            with self.assertRaises(ValueError):  # outputs are never overwritten
                add_depth(source, output)
            with self.assertRaises(FileExistsError):  # depths/ is written once
                write_depth_maps(output)


if __name__ == "__main__":
    unittest.main()
