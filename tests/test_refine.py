# SPDX-License-Identifier: MIT
"""Photo-consistent poses: alignment, pair selection and model files (no COLMAP run)."""
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest

from splatrig.geometry import Pose
from splatrig.refine import (align, angle_deg, apply, matmul, quaternion, read_text_model,
                             refine_poses, rig_config, rotation_matrix, select_pairs,
                             visible_points, write_model)

PARAMS = (100.0, 100.0, 100.0, 100.0)  # 200 x 200 pinhole, 90 degrees
SIZE = (200, 200)


def yaw_pose(centre, degrees):
    """Camera looking along world +X turned `degrees` about world +Z (OpenCV axes)."""
    a = math.radians(degrees)
    forward, right = (math.cos(a), math.sin(a), 0.0), (math.sin(a), -math.cos(a), 0.0)
    down = (0.0, 0.0, -1.0)
    m = [[right[i], down[i], forward[i]] for i in range(3)]  # columns: camera axes in world
    return Pose(centre, quaternion(m))


def wall(x=4.0, step=0.1):
    return [(x, y * step, z * step) for y in range(-30, 31) for z in range(-15, 16)]


class MathTests(unittest.TestCase):
    def test_quaternion_round_trip(self):
        for q in [(1, 0, 0, 0), (0.5, 0.5, -0.5, 0.5), (0.2, -0.3, 0.9, 0.24)]:
            n = math.sqrt(sum(v * v for v in q))
            q = tuple(v / n for v in q)
            back = quaternion(rotation_matrix(q))
            self.assertAlmostEqual(abs(sum(a * b for a, b in zip(q, back))), 1.0, places=9)

    def test_align_recovers_a_similarity(self):
        reference, solved = {}, {}
        turn = rotation_matrix(quaternion([[0, -1, 0], [1, 0, 0], [0, 0, 1]]))
        scale, offset = 0.05, [3.0, -2.0, 1.0]
        for i in range(12):  # a straight path: the centres alone do not fix the roll
            pose = yaw_pose((0.3 * i, 0.0, 1.5), 20 * i)
            r = rotation_matrix(pose.quaternion_wxyz)
            reference[f"v1/{i:06d}.png"] = (r, list(pose.translation))
            # solved = inverse similarity of the reference
            back = [[turn[j][i2] for j in range(3)] for i2 in range(3)]
            c = [(pose.translation[k] - offset[k]) / scale for k in range(3)]
            solved[f"v1/{i:06d}.png"] = (matmul(back, r),
                                         [sum(back[a][b] * c[b] for b in range(3))
                                          for a in range(3)])
        result = align(reference, solved)
        self.assertAlmostEqual(result["scale"], scale, places=9)
        self.assertLess(result["centre_error_m"]["max"], 1e-9)
        self.assertLess(result["rotation_error_deg"]["max"], 1e-6)
        # One view 3 degrees off shows up as the largest rotation residual.
        tilt = rotation_matrix((math.cos(math.radians(1.5)), math.sin(math.radians(1.5)), 0, 0))
        name = "v1/000005.png"
        bent = dict(solved)
        bent[name] = (matmul(solved[name][0], tilt), solved[name][1])
        result = align(reference, bent)
        self.assertAlmostEqual(result["rotation_error_deg"]["max"], 3.0, delta=0.3)
        self.assertLess(result["rotation_error_deg"]["median"], 0.3)
        with self.assertRaises(ValueError):
            align(reference, {})


class RigTests(unittest.TestCase):
    def test_views_keep_their_spacing_in_the_rig(self):
        # Front and back views of one panorama, 34 mm apart along the viewing axis.
        front, back = yaw_pose((1.017, 2.0, 0.5), 0), yaw_pose((0.983, 2.0, 0.5), 180)
        rig, apart = rig_config({1: front, 5: back})
        self.assertAlmostEqual(apart, 0.034)
        self.assertEqual(rig[0], {"image_prefix": "v1/", "ref_sensor": True})
        self.assertEqual(rig[1]["image_prefix"], "v5/")
        # cam_from_rig places the front (reference) centre 34 mm behind the back camera.
        self.assertTrue(all(abs(a - b) < 1e-9 for a, b in
                            zip(rig[1]["cam_from_rig_translation"], (0.0, 0.0, -0.034))))
        turned = apply(rotation_matrix(rig[1]["cam_from_rig_rotation"]), (0.0, 0.0, 1.0))
        self.assertTrue(all(abs(a - b) < 1e-9 for a, b in zip(turned, (0.0, 0.0, -1.0))))

    def test_views_with_one_centre_have_no_translation(self):
        rig, apart = rig_config({1: yaw_pose((1, 2, 0.5), 0), 2: yaw_pose((1, 2, 0.5), 40)})
        self.assertEqual(apart, 0.0)
        self.assertEqual(rig[1]["cam_from_rig_translation"], [0.0, 0.0, 0.0])


class PairTests(unittest.TestCase):
    def test_hidden_points_are_not_visible(self):
        pose = yaw_pose((0, 0, 0), 0)
        front, behind = (2.0, 0.0, 0.0), (5.0, 0.0, 0.0)
        seen = visible_points([front, behind, (-3.0, 0.0, 0.0)], pose, SIZE, PARAMS)
        self.assertEqual(seen, {0})  # behind is in the same cell; -X is behind the camera

    def test_covisible_views_and_frame_neighbours_are_paired(self):
        views = [(f"v1/{i:06d}.png", i, 1, yaw_pose((0.2 * i, 0, 0), 0)) for i in range(1, 5)]
        views.append(("v2/000001.png", 1, 2, yaw_pose((0.2, 0, 0), 180)))  # sees nothing
        pairs = select_pairs(views, wall(), SIZE, PARAMS, top=1, neighbours=1)
        self.assertIn(("v1/000001.png", "v1/000002.png"), pairs)
        self.assertTrue(all("v2/" not in a + b for a, b in pairs))
        self.assertEqual(len(set(pairs)), len(pairs))


class ModelTests(unittest.TestCase):
    def test_model_files_round_trip_and_missing_colmap(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            sparse = root / "sparse"
            sparse.mkdir()
            pose = yaw_pose((1.0, 2.0, 3.0), 30)
            records = [{"id": 7, "camera_id": 1, "image_path": "images/00000007.png",
                        "T_world_camera": pose.to_dict()}]
            cameras_txt = "1 PINHOLE 200 200 100 100 100 100\n"
            cameras_bin = struct.pack("<Q", 1) + struct.pack("<iiQQ4d", 1, 1, 200, 200,
                                                             *PARAMS)
            write_model(sparse, records, cameras_bin, cameras_txt, [(1, 2, 3, 10, 20, 30)])
            images, points, error = read_text_model(sparse)
            self.assertIsNone(error)  # no observation tracks
            r, centre = images["00000007.png"]
            self.assertLess(angle_deg(r, rotation_matrix(pose.quaternion_wxyz)), 1e-6)
            self.assertTrue(all(abs(a - b) < 1e-9 for a, b in zip(centre, (1, 2, 3))))
            self.assertEqual(points, [(1.0, 2.0, 3.0, 10, 20, 30)])
            self.assertEqual(struct.unpack("<Q", (sparse / "images.bin").read_bytes()[:8])[0], 1)
            (root / "image-poses.jsonl").write_text(json.dumps(records[0]) + "\n")
            report = refine_poses(root, root / "work", colmap="")
            self.assertFalse(report["refined"])


if __name__ == "__main__":
    unittest.main()
