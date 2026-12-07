# SPDX-License-Identifier: MIT
"""Capture folders written by other recorders, for the console's library and jobs.

The console's own recorder writes capture-log.json beside a Livox bag. A recorder
with its own folder format, such as a phone app's capture bundle, joins the scan
library through a source: a module that SplatRig imports by name and that keeps
its folder format to itself. Its folders sit in the captures folder beside the
console's own, and its datasets go to the same output root.

A source module provides:

- LABEL: a short name shown on its scans, for example "iPhone".
- recognizes(folder) -> bool: whether a folder is one of its captures.
- describe(folder) -> dict, read often and kept cheap:
  started (Unix seconds), duration_s (or None), video (the .360 file names),
  purpose ("scan" or "calibration"), calibration (the calibration.json for this
  capture, or None), calibration_problem (why there is none, shown as is),
  distance_m (or None) and notes, a list of [level, text] with level "good",
  "warn", "bad" or "".
- process(folder, output, *, calibration, gopro_host, progress) -> dict: the
  capture to a dataset in the new folder `output`, returning what
  pipeline.process_capture returns. progress is called with each step's name.
- STAGES (optional): the names process reports, in order.

and, to bring captures in from a device:

- import_status() -> dict with connected (bool) and message (text).
- import_new(captures, progress, scans=None) -> dict with imported, already and
  failed lists; progress is called with a dict holding scan, index, count, bytes
  and total. Without scans it copies every capture not yet here, except those
  deleted in the console; with scans, ids from available(), only those.
- available(captures) -> list (optional; without it the operator cannot choose):
  the captures on the device that are not in the captures folder, each a dict
  with scan (the id import_new takes), started (Unix seconds), duration_s (or
  None), bytes, video (the .360 file names), purpose ("scan" or "calibration")
  and deleted (True when it was deleted in the console).

Sources are named in SPLATRIG_SOURCES, separated by commas. Without it the
console tries splatrig_capture.console and carries on when it is not installed.
"""

from __future__ import annotations

import importlib
import os
from pathlib import Path
import threading
import time

DEFAULT = ("splatrig_capture.console",)
REQUIRED = ("LABEL", "recognizes", "describe", "process")
STATUS_SECONDS = 2.0


def load(names=None, environ=os.environ) -> list:
    """The configured source modules; a named one that cannot be loaded is an error."""
    configured = names is not None or bool(environ.get("SPLATRIG_SOURCES", "").strip())
    if names is None:
        names = [n.strip() for n in environ.get("SPLATRIG_SOURCES", "").split(",") if n.strip()] \
            or list(DEFAULT)
    found = []
    for name in names:
        try:
            module = importlib.import_module(name)
        except ModuleNotFoundError as error:
            # Only the default's own absence is quiet; a broken import is reported.
            if not configured and error.name and name.startswith(error.name):
                continue
            raise ValueError(f"Capture source {name} cannot be loaded: {error}") from error
        missing = [attribute for attribute in REQUIRED if not hasattr(module, attribute)]
        if missing:
            raise ValueError(f"Capture source {name} lacks {', '.join(missing)}")
        found.append(module)
    return found


def find(sources, folder: Path):
    """The source that recognizes a folder, or None."""
    for source in sources:
        try:
            if source.recognizes(folder):
                return source
        except OSError:
            continue
    return None


class Imports:
    """Bring captures in from each source that can, one import per source at a time."""

    def __init__(self, sources, captures: Path, clock=time.monotonic):
        self.captures = captures
        self.sources = {s.LABEL: s for s in sources
                        if hasattr(s, "import_new") and hasattr(s, "import_status")}
        self.clock = clock
        self.lock = threading.Lock()
        self.jobs = {}
        self.devices = {}  # label -> (checked at, status); asking a device takes time

    def jobs_status(self) -> dict:
        with self.lock:
            return {label: dict(job) for label, job in self.jobs.items()}

    def status(self) -> list:
        """Each source's device state and its import, if one ran."""
        result = []
        for label, source in self.sources.items():
            checked = self.devices.get(label)
            if checked is None or self.clock() - checked[0] > STATUS_SECONDS:
                try:
                    state = dict(source.import_status())
                except Exception as error:  # a device check must not break the library
                    state = {"connected": False, "message": str(error)}
                checked = (self.clock(), state)
                self.devices[label] = checked
            with self.lock:
                job = dict(self.jobs[label]) if label in self.jobs else None
            result.append({"label": label, **checked[1],
                           "choose": hasattr(source, "available"), "job": job})
        return result

    def busy(self) -> bool:
        with self.lock:
            return any(job["finished_ns"] is None for job in self.jobs.values())

    def _source(self, label):
        source = self.sources.get(label)
        if source is None:
            raise ValueError("Nothing to import from")
        return source

    def available(self, label) -> list:
        """The captures on a source's device not yet here, newest first."""
        source = self._source(label)
        if not hasattr(source, "available"):
            raise ValueError(f"Scans on the {label} cannot be chosen; import all new scans")
        try:
            scans = [dict(scan) for scan in source.available(self.captures)]
        except (ValueError, OSError):
            raise
        except Exception as error:  # a device problem is reported, never raised into the server
            raise ValueError(f"{type(error).__name__}: {error}") from error
        return sorted(scans, key=lambda scan: scan.get("started") or 0, reverse=True)

    def start(self, label, scans=None) -> list:
        """Import every new capture, or only the chosen ids when scans is given."""
        source = self._source(label)
        if scans is not None:
            if not hasattr(source, "available"):
                raise ValueError(f"Scans on the {label} cannot be chosen; import all new scans")
            if not isinstance(scans, list) or not all(isinstance(s, str) for s in scans):
                raise ValueError("Scans must be a list of scan ids")
            scans = list(dict.fromkeys(scans))
            if not scans:
                raise ValueError("Choose at least one scan to import")
        with self.lock:
            job = self.jobs.get(label)
            if job is not None and job["finished_ns"] is None:
                raise ValueError(f"Already importing from the {label}")
            job = {"started_ns": time.time_ns(), "finished_ns": None, "progress": None,
                   "result": None, "error": None}
            self.jobs[label] = job
        threading.Thread(target=self._run, args=(source, job, scans), daemon=True).start()
        return self.status()

    def _run(self, source, job, scans=None):
        def progress(value):
            with self.lock:
                job["progress"] = dict(value)
        result = error = None
        try:
            # A source that cannot list its captures is never handed a choice.
            result = source.import_new(self.captures, progress) if scans is None else \
                source.import_new(self.captures, progress, scans=scans)
        except Exception as failure:  # reported in the console, never raised into the server
            error = str(failure) if isinstance(failure, (ValueError, OSError)) else \
                f"{type(failure).__name__}: {failure}"
        with self.lock:
            job.update(result=result, error=error, finished_ns=time.time_ns())
