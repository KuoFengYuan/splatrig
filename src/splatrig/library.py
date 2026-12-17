# SPDX-License-Identifier: MIT
"""The scan library: names, status, covers, storage and Recently Deleted.

Captures stay where the recorder wrote them and are not modified. Besides the
console's own (capture-log.json), the library lists folders that a capture source
recognizes (see sources.py), such as phone bundles. What the console
adds lives beside its outputs: datasets in <root>/<capture> and calibrations in
<root>/calibration-<capture> (a number is appended when the folder exists). A scene
trained from a dataset is kept with it, in <root>/<capture>/splat, so that one folder
holds what was made from a scan. <root>/library/<capture>.json holds the name and the
live guide's summary at Stop, and <root>/library/covers/<capture>.jpg a snapshot of
the live map. Deleting moves a capture and its outputs into `.deleted` folders with
a dated marker; restoring moves them back, and they are purged after `keep_days`.
"""

from __future__ import annotations

from datetime import datetime
import json
from pathlib import Path
import re
import shutil
import time

from .evaluate import stored_scores
from .keyframes import quality_notes
from .sources import find

NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}")
NAME_MAX = 40
COVER_MAX = 800_000
DELETED = ".deleted"
SORTS = ("newest", "oldest", "name", "largest")
FILTERS = ("all", "dataset", "unprocessed")
SPLAT_FILES = ("splat.ply", "splat.sog", "splat.spz")
SCENE = re.compile(r"splat(-\d+)?")
SCENE_PARTS = re.compile(r"\.?splat(-\d+)?(-work|-failed)?")
# What outlives the dataset in its folder: scenes trained from it and meshes made from them.
KEPT = re.compile(r"\.?(splat|mesh)(-[A-Za-z0-9._-]+)?")


def default_name(started: float) -> str:
    moment = datetime.fromtimestamp(started)
    part = ("night" if moment.hour < 5 else "morning" if moment.hour < 12 else
            "afternoon" if moment.hour < 17 else "evening" if moment.hour < 21 else "night")
    return f"{moment.strftime('%A')} {part} scan"


def describe(source, folder: Path) -> dict:
    """What a capture source says about one of its folders; {} when it cannot say."""
    try:
        described = source.describe(folder)
    except (OSError, ValueError):
        return {}
    return described if isinstance(described, dict) else {}


def made(folder: Path) -> float:
    """When a job published a folder. A dataset's folder changes again when a scene is
    trained into it or deleted from it, so the dataset itself gives the time."""
    for part in ("process.json", "dataset"):
        if (folder / part).exists():
            return (folder / part).stat().st_mtime
    return folder.stat().st_mtime


def output_folders(root: Path, name: str) -> list[Path]:
    """Datasets (with the scenes trained from them) and calibrations made from a
    capture, newest last, with the work and failed folders of their jobs."""
    if not root.is_dir():
        return []
    pattern = re.compile(rf"(calibration-)?{re.escape(name)}(-\d+)?|"
                         rf"\.(calibration-)?{re.escape(name)}(-\d+)?-(work|failed)")
    found = [p for p in root.iterdir()
             if not p.is_symlink() and p.is_dir() and pattern.fullmatch(p.name)]
    return sorted(found, key=made)


def dataset_folders(root: Path, name: str) -> list[Path]:
    """Finished dataset runs of a capture, newest last."""
    return [p for p in output_folders(root, name)
            if p.name.startswith(name) and (p / "dataset").is_dir()]


def splat_file(folder: Path) -> Path | None:
    """The trained scene in a training run's folder, in whichever format it was exported."""
    for name in SPLAT_FILES:
        if not (folder / name).is_symlink() and (folder / name).is_file():
            return folder / name
    return None


def splat_folders(root: Path, name: str) -> list[Path]:
    """Finished training runs of a capture, newest last. Each is in the folder of the
    dataset it was trained from, which may have been deleted since."""
    found = [scene for run in output_folders(root, name) if run.name.startswith(name)
             for scene in run.iterdir()
             if not scene.is_symlink() and scene.is_dir()
             and SCENE.fullmatch(scene.name) and splat_file(scene)]
    return sorted(found, key=lambda p: p.stat().st_mtime)


def folder_size(path: Path) -> int:
    total = 0
    for item in path.rglob("*"):
        try:
            if item.is_file() and not item.is_symlink():
                total += item.stat().st_size
        except OSError:
            continue
    return total


class Library:
    def __init__(self, captures: Path, root: Path, keep_days=30, clock=time.time, sources=()):
        self.captures, self.root = captures, root
        self.meta_dir = root / "library"
        self.keep_days, self.clock = keep_days, clock
        self.sources = list(sources)
        self._sizes = {}

    def source(self, folder: Path):
        """The capture source of a folder not recorded by the console, or None."""
        if (folder / "capture-log.json").is_file():
            return None
        return find(self.sources, folder)

    def is_scan(self, folder: Path) -> bool:
        return (folder / "capture-log.json").is_file() or self.source(folder) is not None

    # ---------- files ----------
    def capture(self, name) -> Path:
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ValueError("Unknown scan")
        folder = self.captures / name
        if not self.is_scan(folder):
            raise ValueError(f"{name} is not a scan the console can read")
        return folder

    def ids(self) -> list[str]:
        if not self.captures.is_dir():
            return []
        return [f.name for f in self.captures.iterdir()
                if NAME.fullmatch(f.name) and f.is_dir() and self.is_scan(f)]

    def outputs(self, name: str, root: Path | None = None) -> list[Path]:
        """Datasets (with their trained scenes) and calibrations of a capture, newest last."""
        return output_folders(root or self.root, name)

    def splat(self, name: str, datasets=None) -> dict | None:
        """The newest trained scene of a capture and what its training recorded."""
        runs = splat_folders(self.root, name)
        if not runs:
            return None
        try:
            report = json.loads((runs[-1] / "train.json").read_text(encoding="utf-8"))
            report = report if isinstance(report, dict) else {}
        except (OSError, ValueError):
            report = {}
        datasets = dataset_folders(self.root, name) if datasets is None else datasets
        return {"path": str(splat_file(runs[-1])),
                "iterations": report.get("iterations"), "gaussians": report.get("gaussians"),
                "seconds": report.get("seconds"), "bytes": report.get("splat_bytes"),
                "masks": report.get("masks"), "options": report.get("options"),
                "evaluation": stored_scores(runs[-1]),
                # False when the dataset was made again, or deleted, after this training
                "current": bool(datasets) and runs[-1].parent == datasets[-1]}

    def meta(self, name: str) -> dict:
        try:
            value = json.loads((self.meta_dir / f"{name}.json").read_text(encoding="utf-8"))
            return value if isinstance(value, dict) else {}
        except (OSError, ValueError):
            return {}

    def save_meta(self, scan: str, /, **fields):
        self.meta_dir.mkdir(parents=True, exist_ok=True)
        value = {**self.meta(scan), **fields}
        path = self.meta_dir / f"{scan}.json"
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")
        temporary.replace(path)

    def cover_path(self, name: str) -> Path:
        return self.meta_dir / "covers" / f"{name}.jpg"

    # ---------- entries ----------
    def size(self, path: Path) -> int:
        key = str(path)
        try:
            stamp = path.stat().st_mtime
        except OSError:
            return 0
        cached = self._sizes.get(key)
        if cached and cached[0] == stamp:
            return cached[1]
        value = folder_size(path)
        self._sizes[key] = (stamp, value)
        return value

    def entry(self, name: str, *, job=None, queued=(), recording=None,
              calibration: Path | None = None) -> dict:
        folder = self.captures / name
        source = self.source(folder)
        if source is not None:
            described = describe(source, folder)
            started = described.get("started") or folder.stat().st_mtime
            duration = described.get("duration_s")
            finished = True
            video = [m for m in described.get("video") or [] if m.lower().endswith(".360")]
        else:
            described = {}
            try:
                log = json.loads((folder / "capture-log.json").read_text(encoding="utf-8"))
            except (OSError, ValueError):
                log = {}
            lidar, gopro = log.get("lidar", {}), log.get("gopro", {})
            started = lidar.get("started_ns", int(folder.stat().st_mtime * 1e9)) / 1e9
            duration = (lidar["stopped_ns"] - lidar["started_ns"]) / 1e9 \
                if "stopped_ns" in lidar and "started_ns" in lidar else None
            finished = "stopped_ns" in lidar
            video = [m for m in gopro.get("new_media", []) if m.endswith(".360")]
        meta = self.meta(name)
        outputs = self.outputs(name)
        datasets = [p for p in outputs if p.name.startswith(name) and (p / "dataset").is_dir()]
        splat = self.splat(name, datasets)
        calibrations = [p for p in outputs if p.name.startswith("calibration-") and
                        (p / "calibration.json").is_file()]
        # A saved calibration can still protect its recording after a change of root.
        if calibration is not None and calibration.name == "calibration.json" and \
                calibration.parent.parent != self.root and \
                re.fullmatch(rf"calibration-{re.escape(name)}(-\d+)?", calibration.parent.name) and \
                calibration.is_file():
            calibrations.insert(0, calibration.parent)
        current = calibration is not None and any(
            calibration.resolve().is_relative_to(p.resolve()) for p in calibrations)
        running = job is not None and job.get("capture") == name and not job.get("finished_ns")
        status = ("recording" if recording == name else
                  "processing" if running else
                  "queued" if name in queued else
                  "failed" if meta.get("last_error") else
                  "dataset" if datasets else
                  "calibration" if calibrations else "recorded")
        walk = {}  # how the newest dataset's scan was walked
        if datasets:
            try:
                walk = json.loads((datasets[-1] / "process.json").read_text(encoding="utf-8")) \
                    .get("steps", {}).get("keyframes", {})
            except (OSError, ValueError, AttributeError):
                walk = {}
        tags = [source.LABEL] if source is not None else []
        if described.get("purpose") == "calibration":
            tags.append("calibration scan")
        if splat:
            tags.append("3DGS scene")
        if not video:
            tags.append("LiDAR only")
        if current:
            tags.append("current calibration")
        elif calibrations:
            tags.append("calibration")
        return {"id": name, "name": meta.get("name") or default_name(started),
                "custom_name": bool(meta.get("name")), "started": started,
                "duration_s": round(duration, 1) if duration is not None else None,
                "finished": finished, "video": video,
                "size_bytes": self.size(folder) + sum(self.size(p) for p in outputs),
                "status": status, "stage": job.get("stage") if running else None,
                "stages": job.get("stages") if running else None, "tags": tags,
                "dataset": str(datasets[-1] / "dataset") if datasets else None,
                "splat": splat,
                "calibration": str(calibrations[-1] / "calibration.json") if calibrations else None,
                "current_calibration": current, "guide": meta.get("guide"),
                "last_error": meta.get("last_error"),
                "cover": self.cover_path(name).is_file() or bool(datasets),
                "source": source.LABEL if source is not None else None,
                "purpose": described.get("purpose") or "scan",
                "source_calibration": str(described["calibration"])
                if described.get("calibration") else None,
                "source_calibration_problem": described.get("calibration_problem"),
                "distance_m": described.get("distance_m"),
                "photos": walk.get("selected"), "quality": quality_notes(walk),
                "notes": [list(note) for note in described.get("notes") or []]}

    def list(self, sort="newest", filter="all", query="", **context) -> dict:
        if sort not in SORTS or filter not in FILTERS:
            raise ValueError("Unknown sort or filter")
        entries = [self.entry(name, **context) for name in self.ids()]
        # Automatic names that repeat get numbers, oldest first; custom names stay.
        seen = {}
        for item in sorted(entries, key=lambda e: e["started"]):
            if not item["custom_name"]:
                seen[item["name"]] = seen.get(item["name"], 0) + 1
                if seen[item["name"]] > 1:
                    item["name"] = f"{item['name']} {seen[item['name']]}"
        total = len(entries)
        if filter == "dataset":
            entries = [e for e in entries if e["dataset"]]
        elif filter == "unprocessed":
            entries = [e for e in entries if not e["dataset"]]
        needle = query.strip().casefold()
        if needle:
            entries = [e for e in entries if needle in e["name"].casefold() or needle in e["id"]]
        key = {"newest": lambda e: -e["started"], "oldest": lambda e: e["started"],
               "name": lambda e: e["name"].casefold(), "largest": lambda e: -e["size_bytes"]}[sort]
        entries.sort(key=key)
        return {"scans": entries, "total": total, "found": len(entries),
                "deleted": len(self.deleted()), "storage": self.storage()}

    # ---------- edits ----------
    def rename(self, name: str, title) -> str:
        self.capture(name)
        if not isinstance(title, str):
            raise ValueError("A name must be text")
        title = " ".join(title.split())
        if len(title) > NAME_MAX:
            raise ValueError(f"Names are at most {NAME_MAX} characters")
        self.save_meta(name, name=title or None)  # blank returns to the automatic name
        return title

    def set_cover(self, name: str, data: bytes):
        self.capture(name)
        if not data.startswith(b"\xff\xd8") or len(data) > COVER_MAX:
            raise ValueError("A cover must be a JPEG under 800 kB")
        path = self.cover_path(name)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(".tmp")
        temporary.write_bytes(data)
        temporary.replace(path)

    def delete_dataset(self, name: str) -> int:
        """Remove the datasets made from a capture; the recording, calibrations and
        the scenes trained from the datasets stay."""
        self.capture(name)
        removed = 0
        for path in self.outputs(name):
            if path.name.startswith("." + name):
                shutil.rmtree(path)
                removed += 1
            elif path.name.startswith(name):
                for part in path.iterdir():
                    if KEPT.fullmatch(part.name):
                        continue
                    shutil.rmtree(part) if part.is_dir() and not part.is_symlink() \
                        else part.unlink()
                if not any(path.iterdir()):
                    path.rmdir()
                removed += 1
        return removed

    def delete_splat(self, name: str) -> int:
        """Remove the trained scenes of a capture; the recording and datasets stay."""
        self.capture(name)
        removed = 0
        for path in self.outputs(name):
            if not path.name.startswith(name):
                continue
            for part in path.iterdir():
                if not part.is_symlink() and part.is_dir() and SCENE_PARTS.fullmatch(part.name):
                    shutil.rmtree(part)
                    removed += 1
            if not any(path.iterdir()):  # its dataset was deleted earlier
                path.rmdir()
        return removed

    # ---------- Recently Deleted ----------
    def delete(self, names, protected=()) -> list[str]:
        moved = []
        for name in names:
            self.capture(name)
            if name in protected:
                raise ValueError(f"{name} is in use (recording, processing or the current "
                                 "calibration) and cannot be deleted now")
        for name in names:
            stamp = self.clock()
            trash = self.captures / DELETED
            trash.mkdir(exist_ok=True)
            if (trash / name).exists():
                shutil.rmtree(trash / name)
            (self.captures / name).rename(trash / name)
            out_trash = self.root / DELETED / name
            for path in self.outputs(name):
                out_trash.mkdir(parents=True, exist_ok=True)
                path.rename(out_trash / path.name)
            (trash / f"{name}.deleted.json").write_text(
                json.dumps({"deleted": stamp}) + "\n", encoding="utf-8")
            moved.append(name)
        return moved

    def deleted(self) -> list[dict]:
        trash = self.captures / DELETED
        if not trash.is_dir():
            return []
        found = []
        for marker in trash.glob("*.deleted.json"):
            name = marker.name[:-len(".deleted.json")]
            try:
                stamp = json.loads(marker.read_text(encoding="utf-8"))["deleted"]
            except (OSError, ValueError, KeyError, TypeError):
                stamp = marker.stat().st_mtime
            left = self.keep_days - (self.clock() - stamp) / 86400
            meta = self.meta(name)
            try:
                source = self.source(trash / name)
                if source is not None:
                    automatic = default_name(describe(source, trash / name)["started"])
                else:
                    log = json.loads((trash / name / "capture-log.json").read_text(
                        encoding="utf-8"))
                    automatic = default_name(log["lidar"]["started_ns"] / 1e9)
            except (OSError, ValueError, KeyError, TypeError):
                automatic = name
            found.append({"id": name, "name": meta.get("name") or automatic, "deleted": stamp,
                          "days_left": max(0, int(left + 0.999)),
                          "size_bytes": self.size(trash / name) +
                          self.size(self.root / DELETED / name)})
        return sorted(found, key=lambda e: -e["deleted"])

    def restore(self, names) -> list[str]:
        trash, restored = self.captures / DELETED, []
        for name in names:
            if not isinstance(name, str) or not NAME.fullmatch(name) or \
                    not (trash / name).is_dir():
                raise ValueError(f"{name} is not in Recently Deleted")
            if (self.captures / name).exists():
                raise ValueError(f"A scan named {name} already exists")
        for name in names:
            (trash / name).rename(self.captures / name)
            for path in self.outputs(name, self.root / DELETED / name):
                if not (self.root / path.name).exists():
                    path.rename(self.root / path.name)
            shutil.rmtree(self.root / DELETED / name, ignore_errors=True)
            (trash / f"{name}.deleted.json").unlink(missing_ok=True)
            restored.append(name)
        return restored

    def purge(self, names=None, expired_only=False) -> list[str]:
        """Delete for good: the given scans, all of Recently Deleted, or the expired."""
        trash, purged = self.captures / DELETED, []
        for item in self.deleted():
            if names is not None and item["id"] not in names:
                continue
            if expired_only and item["days_left"] > 0:
                continue
            shutil.rmtree(trash / item["id"], ignore_errors=True)
            shutil.rmtree(self.root / DELETED / item["id"], ignore_errors=True)
            (trash / f"{item['id']}.deleted.json").unlink(missing_ok=True)
            (self.meta_dir / f"{item['id']}.json").unlink(missing_ok=True)
            self.cover_path(item["id"]).unlink(missing_ok=True)
            purged.append(item["id"])
        return purged

    def storage(self) -> dict:
        trash = self.captures / DELETED
        scans = sum(self.size(self.captures / name) for name in self.ids())
        outputs = sum(self.size(p) for p in self.root.iterdir()
                      if p.is_dir() and p.name not in {"library", DELETED}) \
            if self.root.is_dir() else 0
        deleted = sum(item["size_bytes"] for item in self.deleted()) if trash.is_dir() else 0
        try:
            free = shutil.disk_usage(self.root if self.root.exists() else self.captures).free
        except OSError:
            free = None
        return {"recordings_bytes": scans, "outputs_bytes": outputs,
                "deleted_bytes": deleted, "free_bytes": free}
