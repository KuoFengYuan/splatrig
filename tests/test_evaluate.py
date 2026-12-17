# SPDX-License-Identifier: MIT
"""Scoring a trained scene against its photos: the runs, the choices and the report."""
import csv
import json
import os
from pathlib import Path
import tempfile
import unittest

from splatrig.evaluate import (choose_pictures, evaluate_scene, headline, photo_records,
                               report_file, scoring_step, spread, stored_scores)
from test_train import fake_trainer

LENSES = ("front", "back")


def rig_dataset(folder: Path, frames=6, masks=True, poses=True) -> Path:
    """Two lenses a frame, photos numbered through the frames as the pipeline does."""
    (folder / "sparse/0").mkdir(parents=True)
    (folder / "images").mkdir()
    if masks:
        (folder / "masks").mkdir()
    (folder / "sparse/0/cameras.txt").write_text("# cameras\n1 PINHOLE 8 8 4 4 4 4\n"
                                                 "2 PINHOLE 8 8 4 4 4 4\n")
    listed, recorded = ["# IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME", "# second line"], []
    for index in range(frames * len(LENSES)):
        name, camera = f"{index + 1:08d}.png", index % len(LENSES) + 1
        (folder / "images" / name).write_bytes(b"photo")
        if masks:
            (folder / "masks" / name).write_bytes(b"mask")
        listed += [f"{index + 1} 1 0 0 0 0 0 0 {camera} {name}", ""]
        recorded.append({"id": index + 1, "camera_id": camera,
                         "capture_id": index // len(LENSES) + 1,
                         "source_image_path": f"images/{LENSES[camera - 1]}/{name}",
                         "image_path": f"images/{name}"})
    (folder / "sparse/0/images.txt").write_text("\n".join(listed) + "\n")
    (folder / "sparse/0/points3D.txt").write_text("# points\n1 0 0 0 0 0 0 0\n")
    if poses:
        (folder / "image-poses.jsonl").write_text(
            "".join(json.dumps(record) + "\n" for record in recorded))
    return folder


def scene(folder: Path, **options) -> Path:
    folder.mkdir(parents=True)
    (folder / "splat.ply").write_bytes(b"ply")
    (folder / "train.json").write_text(json.dumps({
        "iterations": 15000, "gaussians": 1234, "trainer_version": "v1-trained",
        "options": options}))
    return folder


class EvaluateTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.base = Path(self.temporary.name)
        self.trainer = fake_trainer(self.base)
        self.args = self.base / "args.json"
        os.environ["FAKE_TRAINER_ARGS"] = str(self.args)
        os.environ.pop("FAKE_TRAINER", None)
        self.dataset = rig_dataset(self.base / "scan/dataset")
        self.scene = scene(self.base / "scan/splat")

    def tearDown(self):
        os.environ.pop("FAKE_TRAINER", None)
        os.environ.pop("FAKE_TRAINER_ARGS", None)
        self.temporary.cleanup()

    def score(self, **options):
        return evaluate_scene(self.scene, trainer=str(self.trainer), poll_s=0.02, **options)

    def runs(self):
        return [json.loads(line) for line in
                Path(str(self.args) + ".eval").read_text().splitlines()]

    def test_a_scene_is_scored_against_every_photo_of_the_dataset_beside_it(self):
        before = sorted(str(p) for p in self.base.rglob("*"))
        stages = []
        report = self.score(worst=3, progress=stages.append)
        output = self.scene / "evaluation"
        self.assertEqual(stages, ["score", "pictures"])
        self.assertEqual(sorted(p.name for p in output.iterdir()),
                         ["evaluation.json", "evaluation.log", "index.html", "photos.csv", "views"])
        self.assertEqual(sorted(str(p) for p in self.base.rglob("*")
                                if output not in p.parents and p != output and
                                not p.name.endswith(".eval")), before)
        # PSNR is 20 + the photo number's last digit: 21..29, 20, 21, 22 for photos 1..12
        self.assertEqual((report["photos"], report["dataset_photos"], report["every"]), (12, 12, 1))
        self.assertEqual(report["psnr"], {"mean": 24.0, "median": 24.0, "min": 20.0, "max": 29.0,
                                          "p5": 20.0, "p95": 29.0})
        self.assertEqual(report["psnr_aligned"]["mean"], 25.0)
        self.assertEqual((report["ssim"]["mean"], report["lpips"]["mean"]), (0.9, 0.2))
        self.assertEqual((report["masks"], report["trained_on"], report["skipped"], report["retried"]),
                         (True, True, [], 0))
        self.assertEqual((report["trainer_version"], report["gaussians"], report["scene_run"]),
                         ("v9.9.9-test", 1234, "scan"))
        self.assertEqual([(c["camera"], c["lens"], c["photos"], c["psnr"]) for c in report["cameras"]],
                         [(1, "front", 6, 24.3333), (2, "back", 6, 23.6667)])
        self.assertEqual([(row["image"], row["psnr"], row["lens"], row["frame"], row["picture"])
                          for row in report["worst"]],
                         [("00000010.png", 20.0, "back", 5, "views/00000010.png"),
                          ("00000001.png", 21.0, "front", 1, "views/00000001.png"),
                          ("00000011.png", 21.0, "front", 6, "views/00000011.png")])
        self.assertEqual([(row["image"], row["percentile"]) for row in report["typical"]],
                         [("00000002.png", 25), ("00000004.png", 50), ("00000007.png", 75),
                          ("00000009.png", 95)])
        self.assertEqual(sorted(p.name for p in (output / "views").iterdir()),
                         sorted(f"{n:08d}.png" for n in (1, 2, 4, 7, 9, 10, 11)))
        stored = json.loads((output / "evaluation.json").read_text())
        self.assertEqual(stored["psnr"], report["psnr"])
        self.assertEqual(stored_scores(self.scene), {
            "psnr": 24.0, "ssim": 0.9, "lpips": 0.2, "photos": 12, "psnr_aligned": 25.0,
            "trained_on": True})
        with (output / "photos.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 12)
        self.assertEqual(rows[9], {"image": "00000010.png", "camera": "2", "lens": "back",
                                   "frame": "5", "psnr": "20.0", "ssim": "0.9", "lpips": "0.2",
                                   "psnr_aligned": "21.0", "ssim_aligned": "0.91",
                                   "lpips_aligned": "0.19", "scored_fraction": "1.0"})
        page = (output / "index.html").read_text()
        self.assertNotIn("__SPLATRIG_DATA__", page)
        self.assertIn('"image":["00000001.png"', page)
        # The two runs: all photos without pictures, then the pictured ones alone.
        first, second = self.runs()
        self.assertEqual(first, ["eval", str(self.scene / "splat.ply"), "-d", str(self.dataset),
                                 "-o", str(self.scene / ".evaluation-work/scores"), "--eval-all",
                                 "--no-save-eval-images", "-r", "auto", "--max-width", "3840",
                                 "--centralize", "off", "--mask-mode", "ignore"])
        self.assertEqual(second[second.index("-d") + 1], str(self.scene / ".evaluation-work/subset"))
        self.assertNotIn("--no-save-eval-images", second)
        self.assertEqual(report["commands"], [[str(self.trainer), *first], [str(self.trainer), *second]])
        with self.assertRaisesRegex(ValueError, "already scored"):
            self.score()
        again = self.score(worst=0, replace=True)
        self.assertEqual((again["worst"], again["typical"]), ([], []))
        self.assertFalse((output / "views").exists() or (self.scene / ".evaluation-old").exists())

    def test_the_pictured_photos_are_a_dataset_of_their_own(self):
        import splatrig.evaluate as module
        seen = {}
        keep = module.shutil.rmtree

        def look(path, **options):  # what the second run was given, before it is removed
            if Path(path).name == "subset":
                seen["images"] = sorted(p.name for p in (Path(path) / "images").iterdir())
                seen["masks"] = sorted(p.name for p in (Path(path) / "masks").iterdir())
                seen["links"] = all(p.is_symlink() for p in (Path(path) / "images").iterdir())
                seen["listed"] = (Path(path) / "sparse/0/images.txt").read_text()
                seen["cameras"] = (Path(path) / "sparse/0/cameras.txt").read_text()
            keep(path, **options)
        module.shutil.rmtree = look
        try:
            self.score(worst=1)
        finally:
            module.shutil.rmtree = keep
        self.assertEqual(seen["images"], [f"{n:08d}.png" for n in (2, 4, 7, 9, 10)])
        self.assertEqual((seen["masks"], seen["links"]), (seen["images"], True))
        self.assertEqual(seen["listed"].count(".png"), 5)
        self.assertIn("10 1 0 0 0 0 0 0 2 00000010.png\n\n", seen["listed"])
        self.assertEqual(seen["cameras"], (self.dataset / "sparse/0/cameras.txt").read_text())

    def test_every_nth_photo_still_reaches_each_lens(self):
        records = photo_records(self.dataset)
        self.assertEqual([r["camera"] for r in records[:4]], [1, 2, 1, 2])
        self.assertEqual((records[3]["lens"], records[3]["frame"]), ("back", 2))
        self.assertEqual([scoring_step(records, n) for n in (1, 2, 3, 4, 5)], [1, 3, 3, 5, 5])
        report = self.score(every=2, worst=0)
        self.assertEqual((report["every"], report["photos"], report["dataset_photos"]), (3, 4, 12))
        self.assertEqual([c["photos"] for c in report["cameras"]], [2, 2])
        self.assertIn("--test-every", self.runs()[0])
        self.assertNotIn("--eval-all", self.runs()[0])
        for bad in (0, -1, 1.5, True, 1001):
            with self.assertRaisesRegex(ValueError, "whole number from 1 to 1000"):
                self.score(every=bad, replace=True)

    def test_the_scene_settings_are_used_and_a_dataset_can_be_named(self):
        elsewhere = rig_dataset(self.base / "moved/dataset", frames=2, masks=False, poses=False)
        other = scene(self.base / "alone/splat-2", resize="2", max_width=0, mip=True,
                      centralize="by_cameras", calibration_correction=False)
        with self.assertRaisesRegex(ValueError, "not a dataset folder"):
            evaluate_scene(other, trainer=str(self.trainer))
        report = evaluate_scene(other, dataset=elsewhere, trainer=str(self.trainer), poll_s=0.02,
                                worst=1)
        run = self.runs()[0]
        self.assertEqual(run[run.index("--no-save-eval-images") + 1:], [
            "-r", "2", "--max-width", "0", "--centralize", "by_cameras", "--enable-mip",
            "--no-calibration-correction"])
        self.assertEqual((report["masks"], report["photos"]), (False, 4))
        self.assertNotIn("psnr_aligned", report)
        self.assertEqual([(c["lens"], c["photos"]) for c in report["cameras"]], [(None, 2), (None, 2)])
        self.assertEqual(report["worst"][0]["frame"], None)
        # train.json names the dataset when none sits beside the scene
        (other / "train.json").write_text(json.dumps({"dataset": str(elsewhere)}))
        self.assertEqual(evaluate_scene(other, trainer=str(self.trainer), poll_s=0.02, worst=0,
                                        replace=True)["dataset"], str(elsewhere.resolve()))

    def test_failures_publish_nothing_and_keep_the_log(self):
        os.environ["FAKE_TRAINER"] = "evalfail"
        with self.assertRaisesRegex(ValueError, "stopped with code 4.*out of memory.*"
                                    r"splat/\.evaluation-failed"):
            self.score()
        self.assertEqual(sorted(p.name for p in self.scene.iterdir()),
                         [".evaluation-failed", "splat.ply", "train.json"])
        self.assertEqual([p.name for p in (self.scene / ".evaluation-failed").iterdir()],
                         ["evaluation.log"])
        self.assertIsNone(stored_scores(self.scene))
        # The scores stand when only the pictures fail; a success clears the failed folder.
        os.environ["FAKE_TRAINER"] = "nopictures"
        report = self.score(worst=2)
        self.assertRegex(report["pictures_note"], "stopped with code 4")
        self.assertEqual(report["psnr"]["mean"], 24.0)
        self.assertNotIn("picture", report["worst"][0])
        self.assertEqual(sorted(p.name for p in self.scene.iterdir()),
                         ["evaluation", "splat.ply", "train.json"])
        self.assertEqual(sorted(p.name for p in (self.scene / "evaluation").iterdir()),
                         ["evaluation.json", "evaluation.log", "index.html", "photos.csv"])

    def test_photos_the_trainer_skipped_are_tried_once_more(self):
        os.environ["FAKE_TRAINER"] = "skipfirst"  # photos 3 and 4, when among many
        report = self.score(worst=0)
        self.assertEqual((report["photos"], report["skipped"], report["retried"]), (12, [], 2))
        self.assertEqual(report["psnr"]["mean"], 24.0)
        first, second = self.runs()
        self.assertEqual(second[second.index("-d") + 1], str(self.scene / ".evaluation-work/missed"))
        self.assertIn("--no-save-eval-images", second)
        with (self.scene / "evaluation/photos.csv").open(newline="") as stream:
            self.assertEqual([row["image"] for row in csv.DictReader(stream)],
                             [f"{n:08d}.png" for n in range(1, 13)])
        os.environ["FAKE_TRAINER"] = "skipalways"  # photo 3, every time
        report = self.score(worst=0, replace=True)
        self.assertEqual((report["photos"], report["skipped"], report["retried"]),
                         (11, ["00000003.png"], 1))
        self.assertIn('"skipped":["00000003.png"]', (self.scene / "evaluation/index.html").read_text())
        self.assertFalse(any(p.name.startswith(".") for p in self.scene.iterdir()))

    def test_refusals(self):
        with self.assertRaisesRegex(ValueError, "not a scene folder"):
            evaluate_scene(self.dataset, trainer=str(self.trainer))
        with self.assertRaisesRegex(ValueError, "not a program"):
            evaluate_scene(self.scene, trainer=str(self.args))
        (self.scene / ".evaluation-work").mkdir()
        with self.assertRaisesRegex(ValueError, "Work folder already exists"):
            self.score()
        (self.scene / ".evaluation-work").rmdir()
        (self.dataset / "sparse/0/images.txt").write_text("# none\n")
        with self.assertRaisesRegex(ValueError, "lists no photos"):
            self.score()
        self.assertEqual(sorted(p.name for p in self.scene.iterdir()), ["splat.ply", "train.json"])

    def test_reports_must_belong_to_the_scene(self):
        other = self.base / "elsewhere"
        other.mkdir()
        (other / "photos.csv").touch()
        (self.scene / "evaluation").symlink_to(other, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "No such file"):
            report_file(self.scene, "photos.csv")

    def test_small_parts(self):
        self.assertEqual(spread([3.0, 1.0, 2.0, 4.0]),
                         {"mean": 2.5, "median": 3.0, "min": 1.0, "max": 4.0, "p5": 1.0, "p95": 4.0})
        rows = [{"image": str(n), "psnr": float(n)} for n in range(1, 101)]
        low, typical = choose_pictures(rows, 30)
        self.assertEqual([row["image"] for row in low], [str(n) for n in range(1, 31)])
        self.assertEqual([(row["image"], row["percentile"]) for row in typical],
                         [("51", 50), ("76", 75), ("96", 95)])  # the 25th is among the lowest
        self.assertEqual(choose_pictures(rows, 0), ([], []))
        self.assertIsNone(headline(None))
        self.assertIsNone(headline({"psnr": {}}))
        self.assertEqual(headline({"error": "no GPU"}), {"error": "no GPU"})
        self.score(worst=0)
        self.assertEqual(report_file(self.scene, "photos.csv"), self.scene / "evaluation/photos.csv")
        for name in ("../train.json", "/etc/hostname", "views", "none.png"):
            with self.assertRaisesRegex(ValueError, "No such file"):
                report_file(self.scene, name)


if __name__ == "__main__":
    unittest.main()
