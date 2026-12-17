# SPDX-License-Identifier: MIT
"""3DGS training of a dataset by an external trainer.

SplatRig does not train. It starts LichtFeld Studio, a separate program found
through SPLATRIG_LICHTFELD or PATH, on a dataset folder and keeps the splat it
exports. LichtFeld Studio is GPL-3.0; it is run as a program and none of it is
part of this package.

The dataset is read only. The result is a new folder that appears only when the
trainer succeeded:

    splat.ply    the trained scene (splat.sog or splat.spz when that format is chosen)
    train.json   what was run: dataset, trainer and version, settings, splats, seconds
    train.log    the trainer's own output
    evaluation/  the scene scored against its photos (see evaluate.py), added after
                 the scene is in place; score_every 0 leaves it out

The settings (see DEFAULTS) are the trainer's own options under plain names; every
one is passed on the command line, so a run does not depend on the trainer's
defaults. Masks are honoured when the dataset has them (people and the rig are left out of
the loss). The trainer's project file is as large as the splat and is removed
unless keep_project is set; with it LichtFeld can resume the run.
"""

from __future__ import annotations

import atexit
from contextlib import contextmanager
import os
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time

from .alignment import provenance
from .session import read_json, write_json
from .subsets import holdout_plan, photo_records, subset_dataset

TRAINER = "SPLATRIG_LICHTFELD"
PROGRAM = "LichtFeld-Studio"
STAGES = ["load", "train", "save", "score"]
EXPORTS = ("ply", "sog", "spz")
# iterations: training steps. steps_scaler: scales the trainer's whole 30,000-step
# schedule instead (0.5 gives 15,000 steps with every phase halved); when set,
# iterations is not used. sh_degree: colour detail by viewing direction. max_cap:
# most splats. resize: "auto" or a factor the images are reduced by. max_width:
# widest image in pixels, 0 for no limit. centralize: "off" keeps the scene in the
# dataset's coordinates. export: the scene's file format.
# appearance: how differences in exposure and colour between photos are absorbed:
# "exposure" (a per-photo exposure and white-balance model with a local grid, the
# trainer's default), "ppisp" (its per-camera model alone), "bilateral" (the grid
# alone) or "none". mip: anti-aliasing filter. cpu_cache: keep decoded images in
# memory. mask_mode: what the dataset's masks do; "ignore" leaves masked pixels out
# of the loss, "none" trains everything. calibration_correction: a small warp per
# photo that absorbs what the poses and timing missed. score_every: after training,
# the scene is rendered from every Nth photo's camera and compared with the photo
# (1 scores them all, 0 skips the scoring); see evaluate.py.
DEFAULTS = {"iterations": 15000, "steps_scaler": None, "sh_degree": 3, "max_cap": 5_000_000,
            "resize": "auto", "max_width": 3840, "centralize": "off", "export": "ply",
            "appearance": "exposure", "mip": False, "cpu_cache": True,
            "mask_mode": "ignore", "calibration_correction": True, "score_every": 1,
            "holdout_every": 0, "depth_mode": "off", "depth_weight": 0.05}
CHOICES = {"sh_degree": (0, 1, 2, 3), "resize": ("auto", "1", "2", "4", "8"),
           "centralize": ("off", "by_pointcloud", "by_cameras"), "export": EXPORTS,
           "appearance": ("exposure", "ppisp", "bilateral", "none"),
           "depth_mode": ("off", "dataset", "mesh"),
           "mask_mode": ("ignore", "none", "segment", "segment_and_ignore",
                         "alpha_consistent")}
SWITCHES = ("mip", "cpu_cache", "calibration_correction")
APPEARANCE = {"exposure": ["--exposure-correction"],
              "ppisp": ["--no-exposure-correction", "--ppisp"],
              "bilateral": ["--no-exposure-correction", "--bilateral-grid"],
              "none": ["--no-exposure-correction"]}
# A ply scene takes about 250 bytes a splat and the trainer's project file 370, with
# a second copy of the project while it is rewritten: 5 GB at 5 million splats.
BYTES_PER_SPLAT = 1000
STEP = re.compile(rb"(\d+)/(\d+) \| Loss")
ANSI = re.compile(r"\x1b\[[0-9;]*m")

_children = {}  # running trainer -> the folder it writes into
_children_lock = threading.Lock()
_stopping = threading.Event()  # the program is exiting and has stopped the trainers itself


def _stop_children():
    """At exit: a job thread dies with the program, so its trainer is stopped here and
    the gigabytes it had written are removed. The log stays in the work folder."""
    _stopping.set()
    with _children_lock:
        running = list(_children.items())
    for process, partial in running:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        shutil.rmtree(partial, ignore_errors=True)


atexit.register(_stop_children)


def trainer_program(environ=None, which=shutil.which) -> str | None:
    environ = os.environ if environ is None else environ
    return environ.get(TRAINER) or which(PROGRAM)


def whole(value, name: str, low: int, high: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ValueError(f"{name} must be a whole number from {low} to {high}")
    return value


def train_options(value=None) -> dict:
    """The training settings, checked; those not given take their defaults."""
    if value is None:
        value = {}
    if not isinstance(value, dict) or set(value) - set(DEFAULTS):
        raise ValueError("Unknown training setting" if isinstance(value, dict) else
                         "Training settings must be an object")
    options = {**DEFAULTS, **value}
    for name, allowed in CHOICES.items():
        if isinstance(options[name], bool) or options[name] not in allowed:
            raise ValueError(f"{name} must be one of {', '.join(map(str, allowed))}")
    for name in SWITCHES:
        if not isinstance(options[name], bool):
            raise ValueError(f"{name} must be true or false")
    weight = options["depth_weight"]
    if type(weight) not in (float, int) or not 0 < weight <= 100:
        raise ValueError("Depth weight must be a positive number up to 100")
    scaler = options["steps_scaler"]
    if scaler in (None, ""):
        options["steps_scaler"] = None
        whole(options["iterations"], "Training steps", 100, 200_000)
    else:
        if isinstance(scaler, bool) or not isinstance(scaler, (int, float)) or \
                not 0.01 <= scaler <= 10:
            raise ValueError("The step scale must be a number from 0.01 to 10")
        options["steps_scaler"], options["iterations"] = float(scaler), None
    whole(options["max_cap"], "The most splats", 10_000, 50_000_000)
    if options["max_width"] != 0:
        whole(options["max_width"], "The widest image (0 for no limit)", 256, 16384)
    whole(options["score_every"], "Score every Nth photo (0 for none)", 0, 1000)
    every = whole(options["holdout_every"], "Hold out every Nth capture", 0, 1000)
    if every == 1:
        raise ValueError("Holding out every capture leaves no training photos")
    if every and options["centralize"] != "off":
        raise ValueError("Keep the origin as scanned for a shared training and holdout frame")
    return options


def read_progress(log: Path, tail=8192) -> tuple[str, int | None, int | None]:
    """(stage, step, steps) from the end of the trainer's output."""
    try:
        with log.open("rb") as stream:
            stream.seek(0, os.SEEK_END)
            size = stream.tell()
            stream.seek(max(0, size - tail))
            text = stream.read()
    except OSError:
        return "load", None, None
    steps = STEP.findall(text)
    if not steps:
        return "load", None, None
    step, total = int(steps[-1][0]), int(steps[-1][1])
    saving = text.rfind(b"Saving final project")
    return ("save" if saving > text.rfind(steps[-1][0] + b"/") else "train"), step, total


def summary(log: Path) -> dict:
    """Facts the trainer printed: its version, the splat count and the training time."""
    try:
        text = ANSI.sub("", log.read_text(encoding="utf-8", errors="replace"))
    except OSError:
        return {}
    found = {}
    for key, pattern, kind in (("trainer_version", r"version (\S+)", str),
                               ("gaussians", r"Final splats: (\d+)", int),
                               ("train_seconds", r"Training completed in ([\d.]+)s", float),
                               ("steps", r"Initializing trainer with (\d+) iterations", int),
                               ("images", r"Training with (\d+) images", int)):
        match = re.search(pattern, text)
        if match:
            found[key] = kind(match.group(1))
    return found


def last_lines(log: Path, count=3) -> str:
    try:
        text = ANSI.sub("", log.read_text(encoding="utf-8", errors="replace"))
    except OSError:
        return ""
    lines = [line.strip() for line in text.replace("\r", "\n").splitlines()
             if line.strip() and not line.startswith("Training [")]
    return " | ".join(lines[-count:])


@contextmanager
def running(command, log: Path, partial: Path):
    """Run the trainer with its output in log. It is stopped when the block is left
    while it still runs, or when the program exits; partial is what it writes into."""
    with log.open("wb") as stream:
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                   stdin=subprocess.DEVNULL)
    with _children_lock:
        _children[process] = partial
    try:
        yield process
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        with _children_lock:
            _children.pop(process, None)


def training_input(dataset, work, options, progress, detail):
    """Present only training photos to the trainer, retaining the shared seed geometry."""
    metadata = dataset / "report.json"
    info = provenance(read_json(metadata)) if metadata.is_file() else {}
    mode = options["depth_mode"]
    if not options["holdout_every"] and mode == "off":
        return dataset, info
    records = photo_records(dataset)
    names = {r["image"] for r in records}
    if options["holdout_every"]:
        info["holdout"] = holdout_plan(dataset, records, options["holdout_every"])
        names.difference_update(info["holdout"]["held_out_images"])
    depths = None
    if mode == "dataset":
        depths = dataset / "depths"
        if not depths.is_dir():
            raise ValueError("No depths/ in the dataset. Choose mesh depth or turn depth off")
        if (dataset / "depth-report.json").is_file():
            report = read_json(dataset / "depth-report.json")
            if report.get("pose_revision") != info.get("pose_revision"):
                raise ValueError("Depth maps and dataset have different pose revisions")
            report.pop("views", None)
            info["mesh_depth"] = report
    elif mode == "mesh":
        from .depthmaps import write_mesh_depth
        if progress:
            progress("depth")
        (work / "geometry").mkdir()
        info["mesh_depth"] = write_mesh_depth(dataset, work / "geometry", progress=detail)
        depths = work / "geometry/depths"
    if names and names.issubset(info.get("mesh_depth", {}).get("empty_images", [])):
        raise ValueError("No supported depth in the training views")
    if depths is not None:
        info["training_depth"] = {"format": "float32 TIFF", "units": "meters",
                                  "axis": "camera Z", "invalid": 0, "maps": len(names)}
    subset_dataset(dataset, work / "input", names, training=True, depths=depths)
    return work / "input", info


def train_dataset(dataset: Path, output: Path, *, options=None, trainer=None,
                  keep_project=False, bytes_needed=None, progress=None,
                  detail=None, poll_s=1.0) -> dict:
    """Train a 3DGS scene from a SplatRig dataset folder into a new output folder.

    options holds the settings that differ from DEFAULTS. progress, if given, is called
    with each stage as it starts (optional "depth", "load", "train", "save", "score"); detail with
    (step, steps) while training. The scoring comes after the scene is in place: when it
    fails the scene stays, and the report says why under "evaluation".
    """
    dataset, output = dataset.resolve(), output.resolve()
    if not (dataset / "sparse/0/cameras.txt").is_file() or not (dataset / "images").is_dir():
        raise ValueError(f"{dataset} is not a dataset folder (no sparse/0 or images)")
    if output.exists():
        raise ValueError(f"Output already exists: {output}")
    if output.is_relative_to(dataset):
        raise ValueError("The output must be outside the dataset folder")
    options = train_options(options)
    program = trainer or trainer_program()
    if not program:
        raise ValueError(f"3DGS training is off: {PROGRAM} not found "
                         f"(set {TRAINER} or put it on PATH)")
    if not os.access(program, os.X_OK):
        raise ValueError(f"{program} is not a program that can be run")
    output.parent.mkdir(parents=True, exist_ok=True)
    if bytes_needed is None:
        bytes_needed = max(500_000_000, options["max_cap"] * BYTES_PER_SPLAT)
    free = shutil.disk_usage(output.parent).free
    if free < bytes_needed:
        raise ValueError(f"Training needs about {bytes_needed / 1e9:.1f} GB free in "
                         f"{output.parent}; {free / 1e9:.1f} GB is free")
    masks = (dataset / "masks").is_dir() and options["mask_mode"] != "none"
    work = output.with_name(f".{output.name}-work")
    if work.exists():
        raise ValueError(f"Work folder already exists: {work}")
    (work / "trainer").mkdir(parents=True)
    log = work / "train.log"
    steps = ["-i", str(options["iterations"])] if options["steps_scaler"] is None else \
        ["--steps-scaler", f"{options['steps_scaler']:g}"]
    scene = f"splat.{options['export']}"
    command = [program, "--headless", *steps, "--sh-degree", str(options["sh_degree"]),
               "--max-cap", str(options["max_cap"]), "-r", options["resize"],
               "--max-width", str(options["max_width"]), "--centralize", options["centralize"],
               "--export", options["export"], *APPEARANCE[options["appearance"]],
               *(["--enable-mip"] if options["mip"] else []),
               *([] if options["cpu_cache"] else ["--no-cpu-cache"]),
               *([] if options["calibration_correction"] else ["--no-calibration-correction"]),
               *(["--mask-mode", options["mask_mode"]] if masks else []),
               *(["--use-depth-loss", "--depth-loss-mode", "metric", "--no-depth-auto-generate",
                  "--depth-loss-weight", str(options["depth_weight"])]
                 if options["depth_mode"] != "off" else [])]
    started = time.monotonic()
    try:
        input_folder, info = training_input(dataset, work, options, progress, detail)
        if input_folder != dataset and shutil.disk_usage(work).free < bytes_needed:
            raise ValueError("Insufficient space for training after preparing the dataset")
        command.extend(["-d", str(input_folder), "-o", str(work / "trainer")])
        stage = None
        with running(command, log, work / "trainer") as process:
            while True:
                code = process.poll()
                now, step, steps = read_progress(log)
                if code is None or stage is None:
                    if now != stage and STAGES.index(now) >= STAGES.index(stage or "load"):
                        stage = now
                        if progress:
                            progress(stage)
                    if detail and step is not None:
                        detail(step, steps)
                if code is not None:
                    break
                time.sleep(poll_s)
        if code != 0:
            said = last_lines(log)
            raise ValueError(f"The trainer stopped with code {code}" +
                             (f": {said}" if said else "") + f"; see {log.name} in the "
                             f"{output.name} failed folder")
        splats = sorted((work / "trainer").glob(f"*.{options['export']}"),
                        key=lambda p: p.stat().st_mtime)
        if not splats:
            raise ValueError("The trainer finished without exporting a splat")
        splats[-1].rename(work / scene)
        project = None
        for path in (work / "trainer").glob("*.licht"):
            if keep_project:
                path.rename(work / "project.licht")
                project = "project.licht"
            else:
                path.unlink()
        for name in ("training_config.json",):
            if (work / "trainer" / name).is_file():
                (work / "trainer" / name).rename(work / name)
        shutil.rmtree(work / "trainer")
        if input_folder != dataset and not project:
            shutil.rmtree(input_folder)
        said = summary(log)
        report = {"dataset": str(dataset), "dataset_run": dataset.parent.name, **info,
                  "trainer": program, **said, "command": command, "options": options,
                  "iterations": said.get("steps", options["iterations"]), "masks": masks,
                  "seconds": round(time.monotonic() - started, 1),
                  "splat": scene, "splat_bytes": (work / scene).stat().st_size,
                  "project": project}
        report.pop("steps", None)
        write_json(work / "train.json", report)
    except BaseException:
        if _stopping.is_set():
            # The console stopped this worker. A traceback from a daemon thread
            # can race the interpreter closing stderr.
            raise SystemExit from None
        failed = output.with_name(f".{output.name}-failed")
        shutil.rmtree(failed, ignore_errors=True)
        shutil.rmtree(work / "trainer", ignore_errors=True)  # gigabytes of partial output
        shutil.rmtree(work / "input", ignore_errors=True)
        shutil.rmtree(work / "geometry", ignore_errors=True)
        work.rename(failed)
        raise
    work.rename(output)
    evaluation = None
    if options["score_every"]:
        from .evaluate import evaluate_scene
        if progress:
            progress("score")
        try:
            evaluation = evaluate_scene(output, dataset=dataset, trainer=program,
                                        every=options["score_every"], poll_s=poll_s)
        except (ValueError, OSError) as failure:
            evaluation = {"error": str(failure)}
    return {**report, "output": str(output), "splat": str(output / scene),
            "evaluation": evaluation}


def open_viewer(splat: Path, *, trainer=None, environ=None) -> dict:
    """Show a trained splat in the trainer's own viewer, on this machine's display."""
    environ = os.environ if environ is None else environ
    program = trainer or trainer_program(environ)
    if not program:
        raise ValueError(f"{PROGRAM} not found (set {TRAINER} or put it on PATH)")
    if not splat.is_file():
        raise ValueError("This scan has no trained scene")
    if not (environ.get("DISPLAY") or environ.get("WAYLAND_DISPLAY")):
        raise ValueError("No display to open the viewer on; open the splat path in "
                         f"{PROGRAM} yourself")
    process = subprocess.Popen([program, "-v", str(splat)], stdin=subprocess.DEVNULL,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               start_new_session=True)
    return {"opened": str(splat), "pid": process.pid}
