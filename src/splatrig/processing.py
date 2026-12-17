# SPDX-License-Identifier: MIT
"""Calibration, dataset and training jobs started from the live console.

One job runs at a time in a background thread. Results go to the project's runs/
folder by default. Captures stay separate and unchanged. The pipeline publishes
each job's new folder only on success. The console remembers the newest calibration,
camera offset and training settings in <root>/console.json, so a restarted
console shows the camera pose again.

A training job takes the newest dataset of a capture and writes the scene into
that dataset's folder, as <capture>/splat, with an external trainer (see train.py),
then scores the scene against its photos (see evaluate.py).
It may wait in line behind the dataset job of the same capture; the dataset is
looked up when the training starts.

A capture from another recorder (see sources.py) is made into a dataset by its
source, with the calibration that came with it; the console's own calibration and
camera offset neither apply to it nor change because of it.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import threading
import time

from .keyframes import quality_notes
from .library import dataset_folders
from .paths import default_output_root
from .sources import find
from .train import train_options

NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}")
SETTINGS = "console.json"
STAGES = {"calibrate": ["video", "fit"],
          "dataset": ["lidar", "slam", "video", "frames", "assembly", "views", "masks", "colors",
                      "export", "people", "refine"],
          "train": ["load", "train", "save", "score"]}
MAX_OFFSET_M = 2.0


def unique_folder(root: Path, name: str) -> Path:
    candidate, number = root / name, 2
    while candidate.exists() or (root / f".{candidate.name}-work").exists():
        candidate, number = root / f"{name}-{number}", number + 1
    return candidate


def camera_offset(value) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            or abs(v) > MAX_OFFSET_M for v in value):
        raise ValueError(f"Camera offset must be three numbers within ±{MAX_OFFSET_M} m")
    return tuple(float(v) for v in value)


def default_calibrate(capture, output, *, gopro_host=None, progress=None):
    from .pipeline import calibrate_capture
    return calibrate_capture(capture, output, gopro_host=gopro_host, progress=progress)


def default_process(capture, output, *, calibration, camera_offset, gopro_host=None,
                    progress=None):
    from .pipeline import process_capture
    return process_capture(capture, output, calibration=calibration,
                           camera_offset=camera_offset, gopro_host=gopro_host,
                           progress=progress)


def default_train(dataset, output, *, options=None, progress=None, detail=None):
    from .train import train_dataset
    return train_dataset(dataset, output, options=options, progress=progress, detail=detail)


def default_trainer():
    from .train import trainer_program
    return trainer_program()


def train_result(report: dict) -> dict:
    """The facts the console shows about a finished training."""
    from .evaluate import headline
    return {"splat": report.get("splat"), "iterations": report.get("iterations"),
            "evaluation": headline(report.get("evaluation")),
            "gaussians": report.get("gaussians"), "seconds": report.get("seconds"),
            "bytes": report.get("splat_bytes"), "masks": report.get("masks"),
            "images": report.get("images"), "options": report.get("options")}


def dataset_result(report: dict) -> dict:
    """The facts the console shows about a finished dataset."""
    steps = report.get("steps", {})
    mask = steps.get("masks", {})
    people = mask.get("people", {})
    keyframes = steps.get("keyframes", {})
    return {"dataset": report.get("dataset"),
            "images": steps.get("dataset", {}).get("frames"),
            "points": steps.get("dataset", {}).get("voxel_points"),
            "keyframes": keyframes.get("selected"),
            "too_fast": keyframes.get("too_fast"),
            "quality": quality_notes(keyframes),
            "masks": mask.get("masks"),
            "people": people.get("person_fraction_by_camera") is not None,
            "mask_note": people.get("skipped") or people.get("failed"),
            "provisional": report.get("provisional", True)}


class Processor:
    def __init__(self, captures: Path, root: Path, gopro_host: str | None = None,
                 calibrate=default_calibrate, process=default_process, on_mount=None,
                 on_finish=None, sources=(), train=default_train, trainer=default_trainer):
        self.captures, self.root = captures, root
        self.sources = list(sources)
        self.gopro_host = gopro_host
        self.calibrate, self.process = calibrate, process
        self.train, self.trainer = train, trainer  # trainer() -> the program, or None
        self.on_mount = on_mount  # called with (calibration path, offset) after a change
        self.on_finish = on_finish  # called with each finished job
        self.queue = []  # waiting jobs: {"kind", "capture", "offset", "calibration"}
        self.lock = threading.Lock()
        self.job = None
        self.thread = None
        self.training = train_options()  # the settings of the last training started
        self.settings = self.load_settings()

    # ---------- settings ----------
    def load_settings(self) -> dict:
        settings = {"calibration": None, "camera_offset": [0.0, 0.0, 0.0]}
        path = self.root / SETTINGS
        # Keep the same rig settings when switching the default output location.
        # Custom capture collections and output roots have their own settings.
        if not path.exists() and self.captures == Path.home() / "captures" and \
                self.root == default_output_root():
            path = Path.home() / "splatrig-runs" / SETTINGS
        try:
            stored = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return settings
        try:
            settings["camera_offset"] = list(camera_offset(stored.get("camera_offset")))
            if stored.get("calibration") and Path(stored["calibration"]).is_file():
                settings["calibration"] = stored["calibration"]
        except (OSError, TypeError, ValueError, AttributeError):
            pass  # no or unreadable settings: start without a calibration
        try:
            self.training = train_options(stored.get("training"))
        except (OSError, ValueError, AttributeError):
            pass  # the defaults
        return settings

    def save_settings(self):
        self.root.mkdir(parents=True, exist_ok=True)
        path = self.root / SETTINGS
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps({**self.settings, "training": self.training},
                                        indent=2) + "\n", encoding="utf-8")
        temporary.replace(path)

    def calibration(self) -> Path | None:
        value = self.settings["calibration"]
        return Path(value) if value else None

    def measured_offset(self):
        """The current calibration's accelerometer offset estimate, if any."""
        path = self.calibration()
        try:
            value = json.loads(path.read_text(encoding="utf-8")).get("camera_offset_m") \
                if path else None
            return camera_offset(value) if value is not None else None
        except (OSError, ValueError, AttributeError):
            return None

    # ---------- captures ----------
    def capture(self, name) -> Path:
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ValueError("Unknown capture")
        folder = self.captures / name
        if not (folder / "capture-log.json").is_file() and self.source(folder) is None:
            raise ValueError(f"{name} is not a capture the console can process")
        return folder

    def source(self, folder: Path):
        """The capture source of a folder not recorded by the console, or None."""
        if (folder / "capture-log.json").is_file():
            return None
        return find(self.sources, folder)

    def source_calibration(self, source, folder: Path, kind: str) -> str:
        """The calibration a source capture brings, or why it cannot be processed."""
        if kind != "dataset":
            raise ValueError(f"{source.LABEL} scans bring their calibration with them; "
                             "calibrate the mount where they were recorded")
        described = source.describe(folder)
        if described.get("purpose") == "calibration":
            raise ValueError("This is a calibration scan; make datasets from ordinary scans")
        if not (described.get("video") or []):
            raise ValueError("This scan has no MAX2 recording, so it cannot become a dataset")
        calibration = described.get("calibration")
        if not calibration:
            raise ValueError(described.get("calibration_problem") or
                             f"No calibration came with this {source.LABEL} scan")
        return str(calibration)

    def list_captures(self, limit=30) -> list[dict]:
        found = []
        if self.captures.is_dir():
            for folder in self.captures.iterdir():
                if NAME.fullmatch(folder.name) and (folder / "capture-log.json").is_file():
                    found.append(folder)
        found.sort(key=lambda f: f.stat().st_mtime, reverse=True)
        result = []
        for folder in found[:limit]:
            try:
                log = json.loads((folder / "capture-log.json").read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            lidar, gopro = log.get("lidar", {}), log.get("gopro", {})
            duration = (lidar["stopped_ns"] - lidar["started_ns"]) / 1e9 \
                if "stopped_ns" in lidar and "started_ns" in lidar else None
            result.append({"name": folder.name,
                           "duration_s": round(duration, 1) if duration is not None else None,
                           "video": [m for m in gopro.get("new_media", []) if m.endswith(".360")],
                           "finished": "stopped_ns" in lidar})
        return result

    # ---------- jobs ----------
    def busy(self) -> bool:
        with self.lock:
            return self.job is not None and self.job["finished_ns"] is None

    def status(self) -> dict:
        with self.lock:
            return self._status()

    def _status(self) -> dict:
        """Status with the lock held."""
        job = json.loads(json.dumps(self.job)) if self.job else None
        queue = [{"kind": q["kind"], "capture": q["capture"]} for q in self.queue]
        calibration = None
        path = self.calibration()
        if path:
            calibration = {"path": str(path), "name": path.parent.name}
            try:
                report = json.loads(path.read_text(encoding="utf-8"))
                calibration.update(correlation=round(report["magnitude_correlation"], 4),
                                   weak_axis=bool(report.get("weak_axis")),
                                   camera_offset_m=report.get("camera_offset_m"))
            except (OSError, ValueError, KeyError, TypeError):
                pass
        return {"job": job, "queue": queue, "calibration": calibration,
                "camera_offset": self.settings["camera_offset"], "output_root": str(self.root),
                "trainer": self.trainer(), "training": dict(self.training)}

    def dataset(self, name: str) -> Path | None:
        """The newest dataset made from a capture."""
        runs = dataset_folders(self.root, name)
        return runs[-1] / "dataset" if runs else None

    def start(self, kind: str, name, offset=None, options=None) -> dict:
        if kind not in STAGES:
            raise ValueError("Unknown job")
        capture = self.capture(name)
        offset = camera_offset(offset if offset is not None else self.settings["camera_offset"])
        source = self.source(capture) if kind != "train" else None
        calibration = self.source_calibration(source, capture, kind) if source else None
        if kind == "train":
            if not self.trainer():
                raise ValueError("3DGS training is off: LichtFeld Studio was not found "
                                 "(set SPLATRIG_LICHTFELD)")
            with self.lock:
                coming = [q for q in self.queue if q["capture"] == name and
                          q["kind"] == "dataset"]
                if self.job and self.job["finished_ns"] is None and \
                        self.job["capture"] == name and self.job["kind"] == "dataset":
                    coming.append(self.job)
            if self.dataset(name) is None and not coming:
                raise ValueError("Make the 3DGS dataset first; training starts from it")
            options = train_options(options if options is not None else self.training)
            self.training = options
            self.save_settings()
        else:
            options = None
        if kind == "dataset" and source is None and self.calibration() is None:
            raise ValueError("No calibration yet: record a rotation of the fixed rig, "
                             "then press Use as calibration")
        with self.lock:
            if self.job is not None and self.job["finished_ns"] is None:
                if any(q["capture"] == name and q["kind"] == kind for q in self.queue) or \
                        (self.job["capture"] == name and self.job["kind"] == kind):
                    raise ValueError(f"{name} is already waiting for this job")
                self.queue.append({"kind": kind, "capture": name, "offset": offset,
                                   "calibration": calibration, "options": options})
                return self._status()
            self._begin(kind, capture, name, offset, calibration, options)
        return self.status()

    def _begin(self, kind, capture: Path, name: str, offset, calibration=None, options=None):
        """Start a job now (lock held). calibration is set for a source capture."""
        source = self.source(capture) if calibration else None
        if kind == "train":  # beside the dataset it is trained from
            runs = dataset_folders(self.root, name)
            output = unique_folder(runs[-1] if runs else self.root / name, "splat")
        else:
            output = unique_folder(self.root, f"calibration-{name}" if kind == "calibrate"
                                   else name)
        self.job = {"kind": kind, "capture": name, "output": str(output),
                    "stages": list(getattr(source, "STAGES", STAGES[kind])), "stage": None,
                    "progress": None, "options": options,
                    "started_ns": time.time_ns(), "finished_ns": None,
                    "error": None, "result": None,
                    "source": source.LABEL if source else None, "calibration": calibration}
        if kind == "train" and options["depth_mode"] == "mesh":
            self.job["stages"].insert(0, "depth")
        job = self.job
        self.root.mkdir(parents=True, exist_ok=True)
        self.thread = threading.Thread(target=self._run,
                                       args=(job, capture, output, offset, source),
                                       daemon=True)
        self.thread.start()

    def unqueue(self, name) -> dict:
        with self.lock:
            self.queue = [q for q in self.queue if q["capture"] != name]
        return self.status()

    def _run(self, job, capture: Path, output: Path, offset, source=None):
        def progress(stage):
            with self.lock:
                if job["stage"] == "depth" and stage != "depth":
                    job["progress"] = None
                job["stage"] = stage

        def detail(step, steps):
            with self.lock:
                job["progress"] = [step, steps]
        result = error = None
        try:
            if job["kind"] == "train":
                dataset = self.dataset(job["capture"])
                if dataset is None:  # its dataset job failed, or the dataset was deleted
                    raise ValueError("There is no dataset to train from")
                result = train_result(self.train(dataset, output, options=job["options"],
                                                 progress=progress, detail=detail))
            elif source is not None:
                report = source.process(capture, output, calibration=Path(job["calibration"]),
                                        gopro_host=self.gopro_host, progress=progress)
                result = dataset_result(report)
            elif job["kind"] == "calibrate":
                report = self.calibrate(capture, output, gopro_host=self.gopro_host,
                                        progress=progress)
                result = {"calibration": str(output / "calibration.json"),
                          "correlation": round(report["magnitude_correlation"], 4),
                          "residual_ratio": round(report["residual_ratio"], 4),
                          "weak_axis": bool(report.get("weak_axis")),
                          "offset_vs_command_ack_ms": round(report["offset_vs_command_ack_ms"], 1),
                          "camera_offset_m": report.get("camera_offset_m"),
                          "offset_note": (report.get("lever_arm") or {}).get("reason")}
                self.settings["calibration"] = result["calibration"]
                if result["camera_offset_m"]:  # the estimate replaces a hand-entered offset
                    self.settings["camera_offset"] = list(camera_offset(result["camera_offset_m"]))
            else:
                # An offset equal to the calibration's measurement is passed as None, so
                # the dataset records it as measured rather than entered by hand.
                measured = self.measured_offset()
                same = measured is not None and all(abs(a - b) < 1e-9
                                                    for a, b in zip(measured, offset))
                report = self.process(capture, output, calibration=self.calibration(),
                                      camera_offset=None if same else offset,
                                      gopro_host=self.gopro_host, progress=progress)
                result = dataset_result(report)
                self.settings["camera_offset"] = list(offset)
            if source is None and job["kind"] != "train":
                self.save_settings()
                if self.on_mount:
                    self.on_mount(self.calibration(), tuple(self.settings["camera_offset"]))
        except Exception as failure:  # reported in the console, never raised into the server
            error = str(failure) if isinstance(failure, ValueError) else \
                f"{type(failure).__name__}: {failure}"
        with self.lock:
            job.update(result=result, error=error, finished_ns=time.time_ns())
        if self.on_finish:
            try:
                self.on_finish(job)
            except Exception:  # bookkeeping must not stop the queue
                pass
        with self.lock:
            while self.queue:
                item = self.queue.pop(0)
                try:
                    capture = self.capture(item["capture"])
                except ValueError:  # deleted while waiting
                    continue
                self._begin(item["kind"], capture, item["capture"], item["offset"],
                            item.get("calibration"), item.get("options"))
                break

    def interrupted(self) -> str | None:
        """Message for a job cut off by the console stopping, if one is running."""
        with self.lock:
            job = self.job
            if job is None or job["finished_ns"] is not None:
                return None
            output = Path(job["output"])
        return (f"Stopped while processing {job['capture']}; nothing was published. "
                f"Partial work may remain in {output.with_name('.' + output.name + '-work')}")
