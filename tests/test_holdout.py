# SPDX-License-Identifier: MIT
"""Train and rescore whole captures without mixing lenses across the split."""

import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from splatrig.demo import png_bytes
from splatrig.depthmaps import png16_bytes
from splatrig.evaluate import evaluate_scene
from splatrig.subsets import holdout_plan, photo_records, subset_dataset
from splatrig.train import train_dataset, train_options
from test_evaluate import rig_dataset
from test_train import fake_trainer


class HoldoutTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.program = str(fake_trainer(self.base))
        env = patch.dict(os.environ, FAKE_TRAINER_ARGS=str(self.base / "args.json"))
        env.start()
        self.addCleanup(env.stop)
        self.dataset = rig_dataset(self.base / "dataset", frames=5)
        self.output = self.base / "splat"

    def train(self, **options):
        return train_dataset(self.dataset, self.output, options={"holdout_every": 2, **options},
                             trainer=self.program, bytes_needed=0, poll_s=.01)

    def test_training_and_scoring_never_share_a_capture(self):
        expected = {f"{i:08}.png" for i in (1, 2, 5, 6, 9, 10)}
        observed = {}

        def inspect(dataset, folder, names, **kwargs):
            subset_dataset(dataset, folder, names, **kwargs)
            for name in ("images", "masks"):
                observed[name] = {p.name for p in (folder / name).iterdir()}
            observed["records"] = {r["image"] for r in photo_records(folder)}
            self.assertIn("1 0 0 0", (folder / "sparse/0/points3D.txt").read_text())
            self.assertFalse((folder / "sparse/0/images.bin").exists())

        before = {p: p.read_bytes() for p in self.dataset.rglob("*") if p.is_file()}
        with patch("splatrig.train.subset_dataset", inspect):
            result = self.train()
        self.assertEqual(observed, {k: expected for k in ("images", "masks", "records")})
        self.assertEqual(before, {p: p.read_bytes() for p in self.dataset.rglob("*") if p.is_file()})
        self.assertFalse((self.output / "input").exists())
        self.assertEqual(result["holdout"]["held_out_ids"], [2, 4])
        self.assertEqual(result["holdout"]["training_images"], 6)
        evaluation = result["evaluation"]
        self.assertFalse(evaluation["trained_on"])
        self.assertEqual((evaluation["photos"], evaluation["dataset_photos"]), (4, 10))
        self.assertEqual({r["frame"] for r in evaluation["worst"]}, {2, 4})
        self.assertEqual({r["lens"] for r in evaluation["worst"]}, {"front", "back"})
        self.assertIn("Held-out views", (self.output / "evaluation/index.html").read_text())
        self.assertFalse((self.output / "evaluation/holdout").exists())

    def test_scoring_later_verifies_the_original_split(self):
        result = self.train(score_every=0)
        self.assertIsNone(result["evaluation"])
        scored = evaluate_scene(self.output, every=2, trainer=self.program, poll_s=.01)
        self.assertEqual(scored["photos"], 2)
        self.assertEqual({r["frame"] for r in scored["worst"]}, {2, 4})
        self.assertFalse(scored["trained_on"])
        poses = self.dataset / "image-poses.jsonl"
        poses.write_text(poses.read_text().replace('"capture_id": 1', '"capture_id": 10'))
        with self.assertRaisesRegex(ValueError, "differs"):
            evaluate_scene(self.output, replace=True, trainer=self.program)
        self.assertTrue((self.output / "evaluation/index.html").exists())

    def test_setting_errors_and_missing_grouping(self):
        for bad in (True, 1, -1, 2.5, 1001):
            with self.assertRaises(ValueError):
                train_options({"holdout_every": bad})
        with self.assertRaisesRegex(ValueError, "origin"):
            self.train(centralize="by_cameras")
        with self.assertRaisesRegex(ValueError, "positions"):
            self.train(holdout_every=6)
        with self.assertRaisesRegex(ValueError, "No depths"):
            self.train(depth_mode="dataset")
        (self.dataset / "image-poses.jsonl").unlink()
        with self.assertRaisesRegex(ValueError, "capture_id"):
            self.train()
        self.assertFalse(self.output.exists())

    def test_capture_order_with_gaps_and_a_missing_lens(self):
        records = [{"frame": frame, "image": name} for frame, name in
                   [(42, "a"), (7, "b"), (42, "c"), (33, "d"), (81, "e"), (33, "f")]]
        result = holdout_plan(self.dataset, records, 2)
        self.assertEqual(result["held_out_ids"], [33, 81])
        self.assertEqual(result["held_out_images"], ["d", "e", "f"])

    def test_metric_depth_is_explicit_and_training_only(self):
        depths = self.dataset / "depths"
        depths.mkdir()
        for photo in (self.dataset / "images").iterdir():
            photo.write_bytes(png_bytes(8, 8, [[128]*24]*8))
            (depths / photo.name).write_bytes(png16_bytes(8, 8, [[2000]*8]*8))
        # An omitted holdout depth is never read by the trainer.
        (depths / "00000003.png").unlink()
        result = self.train(depth_mode="dataset")
        command = result["command"]
        self.assertEqual(result["training_depth"]["maps"], 6)
        self.assertEqual(result["training_depth"]["units"], "meters")
        self.assertEqual(command[command.index("--depth-loss-weight")+1], "0.05")
        self.assertIn("--use-depth-loss", command)
        self.assertIn("--no-depth-auto-generate", command)
        self.assertEqual(command[command.index("--depth-loss-mode") + 1], "metric")
        self.assertEqual(result["evaluation"]["photos"], 4)
        self.output = self.base / "other"
        (depths / "00000001.png").write_bytes(png16_bytes(1, 1, [[100]]))
        with self.assertRaisesRegex(ValueError, "matching 16-bit"):
            self.train(depth_mode="dataset")
        self.assertFalse(self.output.exists())


if __name__ == "__main__":
    unittest.main()
