# SPDX-License-Identifier: MIT
"""3DGS training by an external trainer: the run itself, console jobs and the library."""
from http.server import ThreadingHTTPServer
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

from splatrig.library import Library, dataset_folders, splat_folders
from splatrig.live import Camera, LidarState, Recorder, make_handler
from splatrig.processing import Processor
from splatrig.startup import trainer_check
from splatrig.train import (DEFAULTS, open_viewer, read_progress, summary, train_dataset,
                            train_options, trainer_program)

# Stands in for the trainer: same options, the same lines the console reads, and
# the two files a run leaves. FAKE_TRAINER chooses how it ends. Its eval command
# scores the photos in the dataset's images folder: PSNR is 20 dB plus the last digit
# of the photo's number, and one dB more after alignment.
FAKE_TRAINER = '''#!{python}
import json, os, re, sys, time
args = sys.argv[1:]
value = lambda flag: args[args.index(flag) + 1]
out = value("-o")
if args[0] == "eval":
    with open(os.environ["FAKE_TRAINER_ARGS"] + ".eval", "a") as stream:
        stream.write(json.dumps(args) + "\\n")
    print("\\x1b[32m[info]\\x1b[0m main.cpp:155  version v9.9.9-test | tag abc", flush=True)
    pictures = "--no-save-eval-images" not in args
    mode = os.environ.get("FAKE_TRAINER", "")
    if mode == "evalfail" or (mode == "nopictures" and pictures):
        print("[error] cuda-device out of memory")
        sys.exit(4)
    names = sorted(os.listdir(os.path.join(value("-d"), "images")))
    names = names[::int(value("--test-every"))] if "--test-every" in args else names
    scores = {{}}
    for name in names:
        psnr = 20.0 + int(re.sub(r"\\D", "", name) or 0) % 10
        one = {{"step": 0, "split": "train", "psnr": psnr, "ssim": 0.9, "lpips": 0.2,
               "masked": True, "evaluated_pixel_fraction": 1.0}}
        if "--no-calibration-correction" not in args:
            one.update(psnr_aligned=psnr + 1, ssim_aligned=0.91, lpips_aligned=0.19)
        if (mode == "skipfirst" and len(names) > 4 and name in names[2:4]) or \\
                (mode == "skipalways" and name.endswith("3.png")):
            one = {{"step": 0, "split": "train", "skipped_reason": "out of memory"}}
        scores[name] = {{"width": 8, "height": 8, "evaluations": [one]}}
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "per_image_metrics.json"), "w") as stream:
        json.dump(scores, stream)
    if pictures:
        os.makedirs(os.path.join(out, "eval_step_0"))
        for name in names:
            with open(os.path.join(out, "eval_step_0", os.path.splitext(name)[0] + ".png"), "wb") as stream:
                stream.write(b"png")
    sys.exit(0)
steps = int(value("-i")) if "-i" in args else int(30000 * float(value("--steps-scaler")))
kind = value("--export")
with open(os.environ["FAKE_TRAINER_ARGS"], "w") as stream:
    json.dump(args, stream)
print("\\x1b[32m[info]\\x1b[0m main.cpp:155  version v9.9.9-test | tag abc")
print("[info] colmap.cpp:1  Training with 16 images (16 camera records)")
print("[info] trainer.cpp:1  Initializing trainer with %d iterations" % steps, flush=True)
mode = os.environ.get("FAKE_TRAINER", "")
if mode == "slow":
    open(os.path.join(out, "project.licht"), "wb").write(b"p" * 64)
    open(os.environ["FAKE_TRAINER_ARGS"] + ".pid", "w").write(str(os.getpid()))
    time.sleep(60)
if mode == "fail":
    print("[error] CUDA out of memory")
    sys.exit(3)
for step in (steps // 2, steps):
    sys.stdout.write("Training [##] 50%% [00m:01s<00m:01s] %d/%d | Loss: 0.0500 | Splats: 1234\\r"
                     % (step, steps))
    sys.stdout.flush()
    time.sleep(0.15)
print("\\n[info] trainer.cpp:1  Saving final project at iteration %d..." % steps, flush=True)
time.sleep(0.15)
open(os.path.join(out, "project.licht"), "wb").write(b"p" * 64)
if mode != "noexport":
    open(os.path.join(out, "splat_%d.%s" % (steps, kind)), "wb").write(b"ply\\n" + b"s" * 100)
print("\\u2713 Training completed in 1.250s (avg 80.0 iter/s)")
print("\\u2713 Final splats: 1234")
'''


def fake_trainer(folder: Path) -> Path:
    program = folder / "LichtFeld-Studio"
    program.write_text(FAKE_TRAINER.format(python=sys.executable), encoding="utf-8")
    program.chmod(0o755)
    return program


def dataset(folder: Path, masks=True) -> Path:
    (folder / "sparse/0").mkdir(parents=True)
    (folder / "sparse/0/cameras.txt").write_text("# cameras\n")
    (folder / "sparse/0/images.txt").write_text("# images\n1 1 0 0 0 0 0 0 1 front-00000.png\n\n")
    (folder / "images").mkdir()
    (folder / "images/front-00000.png").write_bytes(b"image")
    if masks:
        (folder / "masks").mkdir()
    return folder


def capture(root: Path, name: str):
    folder = root / name
    folder.mkdir(parents=True)
    log = {"lidar": {"started_ns": 10**18, "stopped_ns": 10**18 + 30 * 10**9},
           "gopro": {"new_media": ["100GOPRO/GS010040.360"]}}
    (folder / "capture-log.json").write_text(json.dumps(log))
    return folder


class TrainTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.base = Path(self.temporary.name)
        self.trainer = fake_trainer(self.base)
        self.args = self.base / "args.json"
        os.environ["FAKE_TRAINER_ARGS"] = str(self.args)
        os.environ.pop("FAKE_TRAINER", None)
        self.dataset = dataset(self.base / "scan/dataset")

    def tearDown(self):
        os.environ.pop("FAKE_TRAINER", None)
        os.environ.pop("FAKE_TRAINER_ARGS", None)
        self.temporary.cleanup()

    def train(self, **options):
        return train_dataset(self.dataset, self.base / "runs/splat-scan", trainer=str(self.trainer),
                             bytes_needed=0, poll_s=0.02, **options)

    def test_a_run_publishes_the_splat_and_its_report(self):
        before = sorted(str(p) for p in self.dataset.rglob("*"))
        stages, steps = [], []
        report = self.train(options={"iterations": 200}, progress=stages.append,
                            detail=lambda step, total: steps.append((step, total)))
        output = self.base / "runs/splat-scan"
        self.assertEqual(sorted(p.name for p in output.iterdir()),
                         ["evaluation", "splat.ply", "train.json", "train.log"])
        self.assertEqual(stages, ["load", "train", "save", "score"])
        self.assertEqual((report["evaluation"]["photos"], report["evaluation"]["psnr"]["mean"]),
                         (1, 20.0))
        self.assertEqual(report["evaluation"]["report"], str(output / "evaluation/index.html"))
        self.assertEqual(steps[-1], (200, 200))
        self.assertIn((100, 200), steps)
        args = json.loads(self.args.read_text())
        self.assertEqual(args[:args.index("-d")], [
            "--headless", "-i", "200", "--sh-degree", "3", "--max-cap", "5000000", "-r", "auto",
            "--max-width", "3840", "--centralize", "off", "--export", "ply",
            "--exposure-correction", "--mask-mode", "ignore"])
        self.assertEqual(args[args.index("--mask-mode") + 1], "ignore")
        self.assertEqual(args[args.index("-d") + 1], str(self.dataset.resolve()))
        stored = json.loads((output / "train.json").read_text())
        for key, value in {"iterations": 200, "gaussians": 1234, "masks": True, "images": 16,
                           "trainer_version": "v9.9.9-test", "train_seconds": 1.25,
                           "dataset_run": "scan", "splat": "splat.ply", "splat_bytes": 104,
                           "project": None, "options": {**DEFAULTS, "iterations": 200}}.items():
            self.assertEqual(stored[key], value, key)
        self.assertEqual(report["splat"], str(output / "splat.ply"))
        self.assertEqual(sorted(str(p) for p in self.dataset.rglob("*")), before)
        self.assertFalse((self.base / "runs/.splat-scan-work").exists())
        with self.assertRaisesRegex(ValueError, "already exists"):
            self.train()

    def test_a_scene_stays_when_its_scoring_fails_or_is_turned_off(self):
        os.environ["FAKE_TRAINER"] = "evalfail"
        stages = []
        report = self.train(options={"iterations": 100}, progress=stages.append)
        output = self.base / "runs/splat-scan"
        self.assertRegex(report["evaluation"]["error"], "stopped with code 4.*out of memory")
        self.assertEqual(sorted(p.name for p in output.iterdir()),
                         [".evaluation-failed", "splat.ply", "train.json", "train.log"])
        self.assertEqual([p.name for p in (output / ".evaluation-failed").iterdir()],
                         ["evaluation.log"])
        os.environ.pop("FAKE_TRAINER")
        Path(str(self.args) + ".eval").unlink()
        stages.clear()
        report = train_dataset(self.dataset, self.base / "runs/unscored", trainer=str(self.trainer),
                               options={"iterations": 100, "score_every": 0}, bytes_needed=0,
                               poll_s=0.02, progress=stages.append)
        self.assertIsNone(report["evaluation"])
        self.assertEqual(stages, ["load", "train", "save"])
        self.assertFalse(Path(str(self.args) + ".eval").exists())

    def test_without_masks_and_with_the_project_kept(self):
        (self.dataset / "masks").rmdir()
        report = self.train(options={"iterations": 100}, keep_project=True)
        self.assertNotIn("--mask-mode", json.loads(self.args.read_text()))
        self.assertEqual((report["masks"], report["project"]), (False, "project.licht"))
        self.assertTrue((self.base / "runs/splat-scan/project.licht").is_file())

    def test_a_failed_run_publishes_nothing_and_keeps_the_log(self):
        os.environ["FAKE_TRAINER"] = "fail"
        with self.assertRaisesRegex(ValueError, "stopped with code 3.*CUDA out of memory"):
            self.train()
        runs = self.base / "runs"
        self.assertEqual([p.name for p in runs.iterdir()], [".splat-scan-failed"])
        self.assertEqual([p.name for p in (runs / ".splat-scan-failed").iterdir()], ["train.log"])
        os.environ["FAKE_TRAINER"] = "noexport"
        with self.assertRaisesRegex(ValueError, "without exporting"):
            self.train()
        self.assertFalse((runs / "splat-scan").exists())

    def test_a_program_that_exits_takes_its_trainer_with_it(self):
        # As when the console is stopped: the job's thread dies with the program.
        import subprocess
        script = ("import sys, threading, time\nfrom pathlib import Path\n"
                  "from splatrig.train import train_dataset\n"
                  "threading.Thread(target=train_dataset, args=(Path(sys.argv[1]), Path(sys.argv[2])),\n"
                  "                 kwargs=dict(trainer=sys.argv[3], bytes_needed=0, poll_s=0.02),\n"
                  "                 daemon=True).start()\n"
                  "while not Path(sys.argv[4]).exists():\n    time.sleep(0.02)\n")
        pid_file = Path(str(self.args) + ".pid")
        source = Path(__file__).resolve().parents[1] / "src"
        subprocess.run([sys.executable, "-c", script, str(self.dataset),
                        str(self.base / "runs/splat-scan"), str(self.trainer), str(pid_file)],
                       env={**os.environ, "FAKE_TRAINER": "slow", "PYTHONPATH": str(source)},
                       check=True, timeout=30)
        pid = int(pid_file.read_text())
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            try:
                os.kill(pid, 0)
            except ProcessLookupError:
                break
            time.sleep(0.05)
        else:
            self.fail("The trainer outlived the program that started it")
        work = self.base / "runs/.splat-scan-work"
        self.assertEqual([p.name for p in work.iterdir()], ["train.log"])
        self.assertFalse((self.base / "runs/splat-scan").exists())

    def test_refusals(self):
        output = self.base / "runs/splat-scan"
        with self.assertRaisesRegex(ValueError, "not a dataset folder"):
            train_dataset(self.base, output, trainer=str(self.trainer))
        with self.assertRaisesRegex(ValueError, "outside the dataset"):
            train_dataset(self.dataset, self.dataset / "splat", trainer=str(self.trainer))
        with self.assertRaisesRegex(ValueError, "whole number"):
            self.train(options={"iterations": 5})
        with self.assertRaisesRegex(ValueError, "not a program"):
            train_dataset(self.dataset, output, trainer=str(self.args))
        with self.assertRaisesRegex(ValueError, r"needs about .* GB free"):
            train_dataset(self.dataset, output, trainer=str(self.trainer), bytes_needed=10**18)
        self.assertFalse(output.exists() or (self.base / "runs/.splat-scan-work").exists())

    def test_settings_reach_the_trainer_and_the_scene_keeps_its_format(self):
        chosen = {"steps_scaler": 0.01, "sh_degree": 1, "max_cap": 300_000, "resize": "2",
                  "max_width": 0, "centralize": "by_cameras", "export": "sog",
                  "appearance": "ppisp", "mip": True, "cpu_cache": False,
                  "mask_mode": "segment_and_ignore", "calibration_correction": False,
                  "score_every": 1}
        report = self.train(options=chosen)
        args = json.loads(self.args.read_text())
        self.assertEqual(args[:args.index("-d")], [
            "--headless", "--steps-scaler", "0.01", "--sh-degree", "1", "--max-cap", "300000",
            "-r", "2", "--max-width", "0", "--centralize", "by_cameras", "--export", "sog",
            "--no-exposure-correction", "--ppisp", "--enable-mip", "--no-cpu-cache",
            "--no-calibration-correction", "--mask-mode", "segment_and_ignore"])
        self.assertNotIn("-i", args)
        output = self.base / "runs/splat-scan"
        self.assertEqual(sorted(p.name for p in output.iterdir()),
                         ["evaluation", "splat.sog", "train.json", "train.log"])
        scored = json.loads(Path(str(self.args) + ".eval").read_text().splitlines()[0])
        self.assertEqual(scored[:2] + scored[scored.index("--eval-all"):], [
            "eval", str(output / "splat.sog"), "--eval-all", "--no-save-eval-images", "-r", "2",
            "--max-width", "0", "--centralize", "by_cameras", "--enable-mip",
            "--no-calibration-correction", "--mask-mode", "segment_and_ignore"])
        self.assertNotIn("psnr_aligned", report["evaluation"])
        self.assertEqual(report["splat"], str(output / "splat.sog"))
        self.assertEqual(report["iterations"], 300)  # what the trainer said it would run
        self.assertEqual(report["options"], {**DEFAULTS, **chosen, "iterations": None})
        for mode, flags in (("bilateral", ["--no-exposure-correction", "--bilateral-grid"]),
                            ("none", ["--no-exposure-correction"])):
            train_dataset(self.dataset, self.base / f"runs/{mode}", trainer=str(self.trainer),
                          options={"appearance": mode, "mask_mode": "none", "iterations": 100},
                          bytes_needed=0, poll_s=0.02)
            args = json.loads(self.args.read_text())
            self.assertEqual(args[args.index("ply") + 1:args.index("-d")], flags)  # and no masks

    def test_settings_are_checked(self):
        self.assertEqual(train_options(), DEFAULTS)
        self.assertEqual(train_options({"steps_scaler": ""})["iterations"], 15000)
        self.assertEqual(train_options({"steps_scaler": 1})["steps_scaler"], 1.0)
        for bad in ({"iterations": 99}, {"iterations": 15000.5}, {"iterations": True},
                    {"iterations": None}, {"steps_scaler": 0}, {"steps_scaler": "0.5"},
                    {"sh_degree": 4}, {"sh_degree": True}, {"max_cap": 9999}, {"resize": 2},
                    {"resize": "3"}, {"max_width": 100}, {"max_width": -1},
                    {"centralize": "on"}, {"export": "html"}, {"output": "/tmp"}, [1],
                    {"appearance": "auto"}, {"mip": 1}, {"cpu_cache": "yes"},
                    {"mask_mode": "invert"}, {"calibration_correction": None},
                    {"score_every": -1}, {"score_every": 1.5}, {"score_every": True}):
            with self.assertRaises(ValueError, msg=bad):
                train_options(bad)

    def test_finding_the_trainer_and_reading_its_output(self):
        self.assertEqual(trainer_program({"SPLATRIG_LICHTFELD": "/opt/lf"}, lambda name: None),
                         "/opt/lf")
        self.assertEqual(trainer_program({}, lambda name: f"/usr/bin/{name}"),
                         "/usr/bin/LichtFeld-Studio")
        self.assertIsNone(trainer_program({}, lambda name: None))
        log = self.base / "train.log"
        self.assertEqual(read_progress(log), ("load", None, None))
        log.write_bytes(b"[info] Loading dataset\n")
        self.assertEqual(read_progress(log), ("load", None, None))
        log.write_bytes(b"Training [#] 4% [00m:06s<02m:40s] 500/15000 | Loss: 0.1319 | Splats: 10\r"
                        b"Training [#] 46% [02m:49s<03m:19s] 6900/15000 | Loss: 0.0506 | Splats: 5")
        self.assertEqual(read_progress(log), ("train", 6900, 15000))
        with log.open("ab") as stream:
            stream.write(b"\n[info] trainer.cpp:11753  Saving final project at iteration 15000...\n")
        self.assertEqual(read_progress(log)[0], "save")
        self.assertEqual(summary(self.base / "missing.log"), {})
        with self.assertRaisesRegex(ValueError, "no trained scene"):
            open_viewer(self.base / "none.ply", trainer=str(self.trainer), environ={"DISPLAY": ":0"})
        splat = self.base / "splat.ply"
        splat.write_bytes(b"ply")
        with self.assertRaisesRegex(ValueError, "No display"):
            open_viewer(splat, trainer=str(self.trainer), environ={})
        with self.assertRaisesRegex(ValueError, "not found"):
            open_viewer(splat, environ={"PATH": ""})

    def test_start_up_check(self):
        self.assertEqual(trainer_check({}, which=lambda name: None).level, "warn")
        check = trainer_check({"SPLATRIG_LICHTFELD": str(self.trainer)})
        self.assertEqual((check.level, check.detail), ("ok", f"LichtFeld Studio at {self.trainer}"))
        self.assertEqual(trainer_check({"SPLATRIG_LICHTFELD": str(self.args)}).level, "warn")


class FakeTraining:
    def __init__(self):
        self.release = threading.Event()
        self.release.set()
        self.calls = []
        self.fail = False
        self.scores = None  # the evaluation report a training leaves, when set

    def process(self, capture, output, *, calibration, camera_offset, gopro_host=None,
                progress=None):
        progress("lidar")
        self.release.wait(5)
        dataset(output / "dataset")
        return {"dataset": str(output / "dataset"), "steps": {}}

    def train(self, dataset, output, *, options=None, progress=None, detail=None):
        self.calls.append((dataset, output.name))
        self.options = options
        progress("load")
        progress("train")
        detail(7500, 15000)
        self.release.wait(5)
        if self.fail:
            raise ValueError("The trainer stopped with code 3")
        output.mkdir()
        (output / "splat.ply").write_bytes(b"ply")
        report = {"iterations": 15000, "gaussians": 5_000_000, "seconds": 393.0,
                  "splat_bytes": 3, "masks": True, "dataset_run": dataset.parent.name}
        (output / "train.json").write_text(json.dumps(report))
        if self.scores:
            (output / "evaluation").mkdir()
            (output / "evaluation/evaluation.json").write_text(json.dumps(self.scores))
            (output / "evaluation/index.html").write_text("<!doctype html>scores")
        return {**report, "splat": str(output / "splat.ply"), "evaluation": self.scores}


def wait(processor):
    deadline = time.monotonic() + 5
    while (processor.busy() or processor.status()["queue"]) and time.monotonic() < deadline:
        time.sleep(0.01)
    return processor.status()["job"]


class JobTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        base = Path(self.temporary.name)
        self.captures, self.root = base / "captures", base / "runs"
        capture(self.captures, "scan-a")
        self.fake = FakeTraining()
        self.program = "/opt/LichtFeld-Studio"
        self.processor = Processor(self.captures, self.root, process=self.fake.process,
                                   train=self.fake.train, trainer=lambda: self.program)
        self.processor.settings["calibration"] = str(base / "calibration.json")
        (base / "calibration.json").write_text("{}")
        self.library = Library(self.captures, self.root)

    def tearDown(self):
        self.fake.release.set()
        wait(self.processor)
        self.temporary.cleanup()

    def test_training_needs_a_dataset_and_a_trainer(self):
        with self.assertRaisesRegex(ValueError, "Make the 3DGS dataset first"):
            self.processor.start("train", "scan-a")
        self.program = None
        self.assertIsNone(self.processor.status()["trainer"])
        with self.assertRaisesRegex(ValueError, "training is off"):
            self.processor.start("train", "scan-a")
        with self.assertRaises(ValueError):
            self.processor.start("train", "../runs")

    def test_training_waits_for_its_dataset_then_runs(self):
        self.fake.release.clear()
        self.processor.start("dataset", "scan-a")
        status = self.processor.start("train", "scan-a")
        self.assertEqual(status["queue"], [{"kind": "train", "capture": "scan-a"}])
        self.assertEqual(self.library.entry("scan-a")["splat"], None)
        self.fake.release.set()
        job = wait(self.processor)
        self.assertEqual((job["kind"], job["error"], job["stages"]),
                         ("train", None, ["load", "train", "save", "score"]))
        self.assertEqual(job["progress"], [7500, 15000])
        self.assertEqual(Path(job["output"]), self.root / "scan-a/splat")
        self.assertEqual(job["result"]["gaussians"], 5_000_000)
        self.assertEqual(self.fake.calls, [(self.root / "scan-a/dataset", "splat")])
        self.assertEqual(self.fake.options, DEFAULTS)
        entry = self.library.entry("scan-a")
        self.assertEqual(entry["status"], "dataset")
        self.assertIn("3DGS scene", entry["tags"])
        self.assertEqual(entry["splat"], {
            "path": str(self.root / "scan-a/splat/splat.ply"), "iterations": 15000,
            "gaussians": 5_000_000, "seconds": 393.0, "bytes": 3, "masks": True,
            "options": None, "evaluation": None, "current": True})
        self.assertEqual(entry["dataset"], str(self.root / "scan-a/dataset"))

    def test_a_second_training_and_a_remade_dataset(self):
        self.processor.start("dataset", "scan-a")
        wait(self.processor)
        self.processor.start("train", "scan-a")
        wait(self.processor)
        self.processor.start("train", "scan-a")
        job = wait(self.processor)
        self.assertEqual(Path(job["output"]), self.root / "scan-a/splat-2")
        self.assertEqual([p.name for p in splat_folders(self.root, "scan-a")],
                         ["splat", "splat-2"])
        self.assertTrue(self.library.entry("scan-a")["splat"]["current"])
        self.processor.start("dataset", "scan-a")  # made again: the scene is of the earlier one
        wait(self.processor)
        later = time.time() + 5
        os.utime(self.root / "scan-a-2/dataset", (later, later))
        # a scene written into the earlier dataset's folder does not make that dataset the newest
        os.utime(self.root / "scan-a", (later + 5, later + 5))
        self.assertEqual([p.name for p in dataset_folders(self.root, "scan-a")],
                         ["scan-a", "scan-a-2"])
        self.assertFalse(self.library.entry("scan-a")["splat"]["current"])
        (self.root / "scan-a/mesh").mkdir()  # made from the scene, outside the console
        (self.root / "scan-a/process.json").write_text("{}")
        self.assertEqual(self.library.delete_dataset("scan-a"), 2)
        self.assertEqual(sorted(p.name for p in self.root.iterdir() if p.name != "console.json"),
                         ["scan-a"])
        self.assertEqual(sorted(p.name for p in (self.root / "scan-a").iterdir()),
                         ["mesh", "splat", "splat-2"])
        entry = self.library.entry("scan-a")
        self.assertEqual((entry["status"], entry["dataset"]), ("recorded", None))
        self.assertEqual((Path(entry["splat"]["path"]), entry["splat"]["current"]),
                         (self.root / "scan-a/splat-2/splat.ply", False))
        self.processor.start("dataset", "scan-a")  # a new dataset does not land among the old scenes
        job = wait(self.processor)
        self.assertEqual(Path(job["output"]), self.root / "scan-a-2")
        self.assertEqual(self.library.delete_splat("scan-a"), 2)
        self.assertEqual(self.library.entry("scan-a")["splat"], None)
        self.assertEqual(sorted(p.name for p in (self.root / "scan-a").iterdir()), ["mesh"])

    def test_deleting_the_scenes_of_a_deleted_dataset_leaves_nothing(self):
        self.processor.start("dataset", "scan-a")
        wait(self.processor)
        self.processor.start("train", "scan-a")
        wait(self.processor)
        self.library.delete_dataset("scan-a")
        self.assertEqual([p.name for p in (self.root / "scan-a").iterdir()], ["splat"])
        self.assertEqual(self.library.delete_splat("scan-a"), 1)
        self.assertFalse((self.root / "scan-a").exists())

    def test_settings_are_passed_on_and_remembered(self):
        self.processor.start("dataset", "scan-a")
        wait(self.processor)
        with self.assertRaisesRegex(ValueError, "sh_degree must be one of"):
            self.processor.start("train", "scan-a", options={"sh_degree": 7})
        self.assertEqual(self.processor.status()["training"], DEFAULTS)
        chosen = {**DEFAULTS, "iterations": 7000, "max_cap": 1_000_000, "export": "spz"}
        status = self.processor.start("train", "scan-a", options={
            "iterations": 7000, "max_cap": 1_000_000, "export": "spz"})
        self.assertEqual((status["job"]["options"], status["training"]), (chosen, chosen))
        wait(self.processor)
        self.assertEqual(self.fake.options, chosen)
        again = Processor(self.captures, self.root, trainer=lambda: self.program)
        self.assertEqual(again.training, chosen)  # a restarted console offers them again
        self.assertEqual(again.settings["calibration"], self.processor.settings["calibration"])
        self.processor.start("train", "scan-a")  # no settings given: the last ones
        wait(self.processor)
        self.assertEqual(self.fake.options, chosen)

    def test_a_failed_training_is_reported_and_the_dataset_stays(self):
        self.processor.start("dataset", "scan-a")
        wait(self.processor)
        self.fake.fail = True
        self.processor.start("train", "scan-a")
        job = wait(self.processor)
        self.assertEqual((job["error"], job["result"]), ("The trainer stopped with code 3", None))
        self.assertTrue((self.root / "scan-a/dataset").is_dir())
        self.assertEqual(self.processor.settings["calibration"],
                         str(self.root.parent / "calibration.json"))

    def test_deleting_a_scan_takes_its_scene_and_restoring_brings_it_back(self):
        self.processor.start("dataset", "scan-a")
        wait(self.processor)
        self.processor.start("train", "scan-a")
        wait(self.processor)
        self.library.delete(["scan-a"])
        self.assertFalse((self.root / "scan-a").exists())
        self.library.restore(["scan-a"])
        self.assertTrue((self.root / "scan-a/splat/splat.ply").is_file())


class EndpointTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        base = Path(self.temporary.name)
        self.captures, self.root = base / "captures", base / "runs"
        capture(self.captures, "scan-a")
        self.fake = FakeTraining()
        self.processor = Processor(self.captures, self.root, process=self.fake.process,
                                   train=self.fake.train, trainer=lambda: "/opt/LichtFeld-Studio")
        (base / "calibration.json").write_text("{}")
        self.processor.settings["calibration"] = str(base / "calibration.json")
        self.recorder = Recorder(self.captures, Camera(None))
        handler = make_handler(LidarState(), Camera(None), self.recorder,
                               processor=self.processor,
                               library=Library(self.captures, self.root))
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.address = f"http://127.0.0.1:{self.server.server_address[1]}"

    def tearDown(self):
        self.fake.release.set()
        wait(self.processor)
        self.server.shutdown()
        self.server.server_close()
        self.temporary.cleanup()

    def call(self, path, data=None):
        request = urllib.request.Request(
            self.address + path, data=json.dumps(data).encode() if data is not None else None,
            headers={"X-SplatRig": "1", "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                return response.status, json.loads(response.read())
        except urllib.error.HTTPError as error:
            with error:
                return error.code, json.loads(error.read())

    def test_train_view_and_delete(self):
        code, body = self.call("/api/process/train", {"capture": "scan-a"})
        self.assertEqual((code, body["error"]),
                         (409, "Make the 3DGS dataset first; training starts from it"))
        self.assertEqual(self.call("/api/scans/view-splat", {"id": "scan-a"}),
                         (409, {"error": "This scan has no trained scene"}))
        self.assertEqual(self.call("/api/process/dataset", {"capture": "scan-a"})[0], 200)
        wait(self.processor)
        self.fake.release.clear()
        code, body = self.call("/api/process/train", {"capture": "scan-a",
                                                      "options": {"max_cap": 5}})
        self.assertEqual((code, "whole number from 10000" in body["error"]), (409, True))
        code, body = self.call("/api/process/train", {"capture": "scan-a",
                                                      "options": {"steps_scaler": 0.5}})
        self.assertEqual((code, body["job"]["kind"], body["trainer"]),
                         (200, "train", "/opt/LichtFeld-Studio"))
        self.assertEqual((body["job"]["options"]["steps_scaler"],
                          body["job"]["options"]["iterations"]), (0.5, None))
        code, body = self.call("/api/scans/delete-splat", {"id": "scan-a"})
        self.assertEqual((code, "in use" in body["error"]), (409, True))
        self.assertEqual(self.call("/api/scans/scan-a/evaluation/index.html")[0], 404)
        self.fake.scores = {"psnr": {"mean": 29.5}, "ssim": {"mean": 0.94}, "lpips": {"mean": 0.25},
                            "photos": 16}
        self.fake.release.set()
        job = wait(self.processor)
        scores = {"psnr": 29.5, "ssim": 0.94, "lpips": 0.25, "photos": 16, "psnr_aligned": None,
                  "trained_on": True}
        self.assertEqual(job["result"]["evaluation"], scores)
        scan = self.call("/api/scans")[1]["scans"][0]
        self.assertEqual((scan["splat"]["gaussians"], scan["splat"]["current"]), (5_000_000, True))
        self.assertEqual(scan["splat"]["evaluation"], scores)
        with urllib.request.urlopen(self.address + "/api/scans/scan-a/evaluation/index.html",
                                    timeout=10) as response:
            self.assertEqual((response.status, response.headers["Content-Type"], response.read()),
                             (200, "text/html; charset=utf-8", b"<!doctype html>scores"))
        self.assertEqual(self.call("/api/scans/scan-a/evaluation/evaluation.json")[1], self.fake.scores)
        for outside in ("..%2Ftrain.json", "../train.json", "missing.png"):
            self.assertEqual(self.call(f"/api/scans/scan-a/evaluation/{outside}")[0], 404, outside)
        self.assertEqual(self.call("/api/scans/delete-splat", {"id": "scan-a"}),
                         (200, {"removed": 1}))
        self.assertIsNone(self.call("/api/scans")[1]["scans"][0]["splat"])


if __name__ == "__main__":
    unittest.main()
