# SPDX-License-Identifier: MIT
"""Captures from other recorders in the console: listing, datasets and imports."""
from datetime import datetime
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock
import urllib.error
import urllib.request

from splatrig.library import Library
from splatrig.live import Camera, LidarState, Recorder, make_handler
from splatrig.processing import Processor
from splatrig.sources import Imports, find, load

STARTED = datetime(2026, 12, 4, 15, 19, 32).timestamp()


def bundle(captures: Path, name: str, purpose="scan", calibrated=True, video=True) -> Path:
    """A folder in the stand-in source's format: a phone.json the source reads."""
    folder = captures / name
    folder.mkdir(parents=True)
    (folder / "packets.bin").write_bytes(b"x" * 2000)
    (folder / "phone.json").write_text(json.dumps(
        {"started": STARTED, "seconds": 24.5, "purpose": purpose, "calibrated": calibrated,
         "video": ["GS010087.360"] if video else []}))
    return folder


class StandIn:
    """A capture source as a phone app's server package would provide it."""

    LABEL = "iPhone"
    STAGES = ["download", "lidar", "slam"]

    def __init__(self):
        self.release = threading.Event()
        self.release.set()
        self.processed, self.imported = [], []
        self.connected = True
        self.asked = 0

    def recognizes(self, folder):
        return (folder / "phone.json").is_file()

    def describe(self, folder):
        info = json.loads((folder / "phone.json").read_text())
        calibration = folder.parent / "phone" / "calibrations" / "c1.json"
        return {"started": info["started"], "duration_s": info["seconds"],
                "video": info["video"], "purpose": info["purpose"],
                "calibration": calibration if info["calibrated"] else None,
                "calibration_problem": None if info["calibrated"] else
                "The phone had no camera calibration during this scan",
                "distance_m": 7.6, "notes": [["good", "Mount unchanged since calibration (0.8°)"]]}

    def process(self, folder, output, *, calibration, gopro_host, progress):
        self.processed.append((folder.name, output.name, calibration.name, gopro_host))
        for stage in self.STAGES:
            progress(stage)
        self.release.wait(5)
        output.mkdir()
        return {"dataset": str(output / "dataset"), "provisional": True,
                "steps": {"dataset": {"frames": 152, "voxel_points": 469915},
                          "keyframes": {"selected": 19, "too_fast": 217},
                          "masks": {"masks": 152, "people": {"person_fraction_by_camera": {}}}}}

    def import_status(self):
        self.asked += 1
        return {"connected": self.connected,
                "message": "iPhone connected" if self.connected else "Connect the iPhone"}

    def import_new(self, captures, progress):
        progress({"scan": "S2", "index": 1, "count": 1, "bytes": 0, "total": 2000})
        self.release.wait(5)
        if not self.connected:
            raise ValueError("No iPhone found: connect it with USB and unlock it")
        bundle(captures, "S2")
        progress({"scan": "S2", "index": 1, "count": 1, "bytes": 2000, "total": 2000})
        self.imported.append("S2")
        return {"imported": ["S2"], "already": ["S1"], "failed": []}


class Choosing(StandIn):
    """A source that lists the scans on its device, so the operator can choose."""

    ON_PHONE = {"S2": STARTED + 60, "S3": STARTED + 120}

    def available(self, captures):
        return [{"scan": name, "started": started, "duration_s": 24.5, "bytes": 2000,
                 "video": ["GS010088.360"], "purpose": "scan", "deleted": False}
                for name, started in self.ON_PHONE.items() if not (captures / name).exists()]

    def import_new(self, captures, progress, scans=None):
        report = {"imported": [], "already": [], "failed": []}
        for name in list(self.ON_PHONE) if scans is None else scans:
            if name not in self.ON_PHONE:
                report["failed"].append({"scan": name, "error": "not on the iPhone"})
            elif (captures / name).exists():
                report["already"].append(name)
            else:
                bundle(captures, name)
                report["imported"].append(name)
        self.imported.extend(report["imported"])
        return report


def wait(predicate, seconds=5):
    deadline = time.monotonic() + seconds
    while not predicate() and time.monotonic() < deadline:
        time.sleep(0.01)
    return predicate()


class LoadTests(unittest.TestCase):
    def setUp(self):
        self.names = []

    def tearDown(self):
        for name in self.names:
            sys.modules.pop(name, None)

    def module(self, name, **attributes):
        self.names.append(name)
        sys.modules[name] = types.SimpleNamespace(__name__=name, **attributes)

    def test_the_default_source_is_optional_but_must_import_cleanly(self):
        with mock.patch("splatrig.sources.DEFAULT", ("absent_package.console",)):
            self.assertEqual(load(environ={}), [])
        # Installed but broken: an import inside the source fails, which is reported.
        self.names.append("broken_source")
        with tempfile.TemporaryDirectory() as temporary:
            (Path(temporary) / "broken_source.py").write_text("import absent_dependency\n")
            sys.path.insert(0, temporary)
            try:
                with mock.patch("splatrig.sources.DEFAULT", ("broken_source",)):
                    with self.assertRaisesRegex(ValueError, "absent_dependency"):
                        load(environ={})
            finally:
                sys.path.remove(temporary)

    def test_named_sources_are_loaded_and_checked(self):
        self.module("standin_ok", LABEL="X", recognizes=bool, describe=dict, process=print)
        self.module("standin_short", LABEL="Y", recognizes=bool)
        self.assertEqual([m.LABEL for m in load(environ={"SPLATRIG_SOURCES": "standin_ok"})], ["X"])
        with self.assertRaisesRegex(ValueError, "lacks describe, process"):
            load(["standin_short"])
        with self.assertRaisesRegex(ValueError, "cannot be loaded"):
            load(environ={"SPLATRIG_SOURCES": "no_such_source_module"})

    def test_find_picks_the_source_that_recognizes_a_folder(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = bundle(Path(temporary), "S1")
            source = StandIn()
            self.assertIs(find([source], folder), source)
            self.assertIsNone(find([source], Path(temporary)))


class LibraryAndJobTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        base = Path(self.temporary.name)
        self.captures, self.root = base / "captures", base / "runs"
        self.source = StandIn()
        self.library = Library(self.captures, self.root, sources=[self.source])
        self.processor = Processor(self.captures, self.root, "172.20.132.51",
                                   sources=[self.source])
        bundle(self.captures, "S1")
        (self.captures / "phone").mkdir()  # the source's own records are not a scan

    def tearDown(self):
        self.source.release.set()
        wait(lambda: not self.processor.busy())
        self.temporary.cleanup()

    def test_source_scans_are_listed_with_what_the_source_says(self):
        listing = self.library.list()
        self.assertEqual([s["id"] for s in listing["scans"]], ["S1"])
        scan = listing["scans"][0]
        self.assertEqual(scan["source"], "iPhone")
        self.assertEqual(scan["tags"], ["iPhone"])
        self.assertEqual(scan["started"], STARTED)
        self.assertEqual(scan["duration_s"], 24.5)
        self.assertEqual(scan["video"], ["GS010087.360"])
        self.assertTrue(scan["source_calibration"].endswith("c1.json"))
        self.assertEqual(scan["notes"], [["good", "Mount unchanged since calibration (0.8°)"]])
        self.assertEqual(scan["status"], "recorded")
        self.assertGreater(listing["storage"]["recordings_bytes"], 0)
        self.assertEqual((scan["photos"], scan["quality"]), (None, []))
        self.library.rename("S1", "Corridor")
        self.assertEqual(self.library.list()["scans"][0]["name"], "Corridor")

    def test_a_dataset_brings_notes_on_how_the_scan_was_walked(self):
        output = self.root / "S1"
        (output / "dataset").mkdir(parents=True)
        (output / "process.json").write_text(json.dumps({"steps": {"keyframes": {
            "selected": 13, "span_m": 0.96, "candidates": 553, "too_fast": 323}}}))
        scan = self.library.list()["scans"][0]
        self.assertEqual((scan["status"], scan["photos"]), ("dataset", 13))
        self.assertEqual([level for level, _ in scan["quality"]], ["warn"] * 3)
        self.assertIn("within 1.0 m", scan["quality"][0][1])
        (output / "process.json").write_text("not JSON")
        self.assertEqual(self.library.list()["scans"][0]["quality"], [])

    def test_deleting_and_restoring_a_source_scan(self):
        self.assertEqual(self.library.delete(["S1"]), ["S1"])
        self.assertEqual([d["id"] for d in self.library.deleted()], ["S1"])
        self.assertTrue(self.library.deleted()[0]["name"].startswith("Friday"))
        self.library.restore(["S1"])
        self.assertEqual(self.library.ids(), ["S1"])

    def test_a_dataset_job_runs_through_the_source_with_its_calibration(self):
        before = dict(self.processor.settings)
        self.source.release.clear()
        state = self.processor.start("dataset", "S1", [0.1, 0.2, 0.3])
        self.assertEqual(state["job"]["stages"], ["download", "lidar", "slam"])
        self.assertEqual(state["job"]["source"], "iPhone")
        self.assertEqual(self.library.list(**self.context())["scans"][0]["status"], "processing")
        self.source.release.set()
        wait(lambda: not self.processor.busy())
        job = self.processor.status()["job"]
        self.assertIsNone(job["error"])
        self.assertEqual(job["result"]["images"], 152)
        self.assertTrue(job["result"]["people"])
        self.assertEqual(self.source.processed, [("S1", "S1", "c1.json", "172.20.132.51")])
        self.assertEqual(self.processor.settings, before)  # the console's own mount is untouched
        self.assertEqual(self.library.list()["scans"][0]["status"], "recorded")  # no dataset dir

    def context(self):
        state = self.processor.status()
        return {"job": state["job"], "queued": {q["capture"] for q in state["queue"]}}

    def test_source_scans_that_cannot_become_datasets_are_refused(self):
        bundle(self.captures, "uncalibrated", calibrated=False)
        bundle(self.captures, "rotation", purpose="calibration")
        bundle(self.captures, "lidar-only", video=False)
        for name, message in (("uncalibrated", "no camera calibration"),
                              ("rotation", "calibration scan"),
                              ("lidar-only", "no MAX2 recording")):
            with self.assertRaisesRegex(ValueError, message):
                self.processor.start("dataset", name)
        with self.assertRaisesRegex(ValueError, "bring their calibration"):
            self.processor.start("calibrate", "S1")
        self.assertIsNone(self.processor.status()["job"])

    def test_source_jobs_wait_in_the_queue_like_any_other(self):
        bundle(self.captures, "S3")
        self.source.release.clear()
        self.processor.start("dataset", "S1")
        state = self.processor.start("dataset", "S3")
        self.assertEqual(state["queue"], [{"kind": "dataset", "capture": "S3"}])
        self.source.release.set()
        wait(lambda: len(self.source.processed) == 2 and not self.processor.busy())
        self.assertEqual([p[0] for p in self.source.processed], ["S1", "S3"])


class ImportTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.captures = Path(self.temporary.name) / "captures"
        self.source = StandIn()
        self.now = 0.0
        self.imports = Imports([self.source, types.SimpleNamespace(LABEL="no importer")],
                               self.captures, clock=lambda: self.now)

    def tearDown(self):
        self.source.release.set()
        wait(lambda: not self.imports.busy())
        self.temporary.cleanup()

    def test_device_state_is_asked_at_most_every_two_seconds(self):
        self.assertEqual([s["label"] for s in self.imports.status()], ["iPhone"])
        self.imports.status()
        self.assertEqual(self.source.asked, 1)
        self.now = 2.5
        self.source.connected = False
        self.assertFalse(self.imports.status()[0]["connected"])
        self.assertEqual(self.source.asked, 2)

    def test_an_import_reports_progress_and_its_result(self):
        self.source.release.clear()
        self.imports.start("iPhone")
        self.assertTrue(wait(lambda: (self.imports.jobs_status()["iPhone"]["progress"] or {})
                             .get("total") == 2000))
        with self.assertRaisesRegex(ValueError, "Already importing"):
            self.imports.start("iPhone")
        self.source.release.set()
        wait(lambda: not self.imports.busy())
        job = self.imports.jobs_status()["iPhone"]
        self.assertEqual(job["result"]["imported"], ["S2"])
        self.assertEqual(job["progress"]["bytes"], 2000)
        self.assertTrue((self.captures / "S2" / "phone.json").is_file())
        with self.assertRaisesRegex(ValueError, "Nothing to import"):
            self.imports.start("no importer")

    def test_a_failed_import_is_reported_not_raised(self):
        self.source.connected = False
        self.imports.start("iPhone")
        wait(lambda: not self.imports.busy())
        self.assertIn("connect it with USB", self.imports.jobs_status()["iPhone"]["error"])

    def test_only_the_chosen_scans_are_imported(self):
        source = Choosing()
        imports = Imports([source], self.captures)
        self.assertTrue(imports.status()[0]["choose"])
        self.assertEqual([s["scan"] for s in imports.available("iPhone")], ["S3", "S2"])
        imports.start("iPhone", ["S3", "S3"])
        wait(lambda: not imports.busy())
        self.assertEqual(imports.jobs_status()["iPhone"]["result"]["imported"], ["S3"])
        self.assertEqual(source.imported, ["S3"])
        self.assertFalse((self.captures / "S2").exists())
        self.assertEqual([s["scan"] for s in imports.available("iPhone")], ["S2"])

    def test_a_choice_needs_a_source_that_lists_its_scans(self):
        self.assertFalse(self.imports.status()[0]["choose"])
        with self.assertRaisesRegex(ValueError, "cannot be chosen"):
            self.imports.available("iPhone")
        with self.assertRaisesRegex(ValueError, "cannot be chosen"):
            self.imports.start("iPhone", ["S2"])
        imports = Imports([Choosing()], self.captures)
        with self.assertRaisesRegex(ValueError, "at least one"):
            imports.start("iPhone", [])
        with self.assertRaisesRegex(ValueError, "list of scan ids"):
            imports.start("iPhone", "S2")
        self.assertFalse(imports.busy())

    def test_a_device_that_cannot_be_listed_is_reported(self):
        source = Choosing()
        source.available = mock.Mock(side_effect=RuntimeError("usbmuxd went away"))
        with self.assertRaisesRegex(ValueError, "RuntimeError: usbmuxd went away"):
            Imports([source], self.captures).available("iPhone")


class EndpointTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        base = Path(self.temporary.name)
        self.captures, root = base / "captures", base / "runs"
        bundle(self.captures, "S1")
        self.source = StandIn()
        self.library = Library(self.captures, root, sources=[self.source])
        self.processor = Processor(self.captures, root, sources=[self.source])
        self.imports = Imports([self.source], self.captures)
        self.recorder = Recorder(self.captures, Camera(None),
                                 command=[sys.executable, "-c", "pass"])
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(
            LidarState(), Camera(None), self.recorder, processor=self.processor,
            library=self.library, imports=self.imports))
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.base = f"http://127.0.0.1:{self.server.server_address[1]}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        wait(lambda: not self.imports.busy() and not self.processor.busy())
        self.temporary.cleanup()

    def call(self, path, data=None):
        body = json.dumps(data).encode() if data is not None else None
        request = urllib.request.Request(self.base + path, data=body, headers={
            "X-SplatRig": "1", "Content-Type": "application/json"},
            method="POST" if body is not None else "GET")
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                return response.status, json.loads(response.read())
        except urllib.error.HTTPError as error:
            with error:
                return error.code, json.loads(error.read())

    def test_import_and_process_from_the_console(self):
        code, body = self.call("/api/imports")
        self.assertEqual((code, body["sources"][0]["label"]), (200, "iPhone"))
        self.assertTrue(body["sources"][0]["connected"])
        code, body = self.call("/api/imports/start", {"label": "iPhone"})
        self.assertEqual(code, 200)
        wait(lambda: not self.imports.busy())
        self.assertEqual(self.call("/api/status")[1]["imports"]["iPhone"]["result"]["imported"],
                         ["S2"])
        code, listing = self.call("/api/scans")
        self.assertEqual(sorted(s["id"] for s in listing["scans"]), ["S1", "S2"])
        code, body = self.call("/api/process/dataset", {"capture": "S2"})
        self.assertEqual(code, 200)
        wait(lambda: not self.processor.busy())
        self.assertEqual(self.source.processed[0][:3], ("S2", "S2", "c1.json"))
        code, body = self.call("/api/process/calibrate", {"capture": "S2"})
        self.assertEqual(code, 409)
        self.assertIn("bring their calibration", body["error"])

    def test_choose_the_scans_to_import(self):
        chooser = self.imports.sources["iPhone"] = Choosing()
        self.assertTrue(self.call("/api/imports")[1]["sources"][0]["choose"])
        code, body = self.call("/api/imports/available", {"label": "iPhone"})
        self.assertEqual((code, [s["scan"] for s in body["scans"]]), (200, ["S3", "S2"]))
        code, body = self.call("/api/imports/start", {"label": "iPhone", "scans": ["S3"]})
        self.assertEqual(code, 200)
        wait(lambda: not self.imports.busy())
        self.assertEqual(chooser.imported, ["S3"])
        code, listing = self.call("/api/scans")
        self.assertEqual(sorted(s["id"] for s in listing["scans"]), ["S1", "S3"])
        self.assertEqual(self.call("/api/imports/start", {"label": "iPhone", "scans": []})[0], 409)
        self.assertEqual(self.call("/api/imports/available", {"label": "Android"})[0], 409)

    def test_no_import_while_recording(self):
        self.recorder.process = types.SimpleNamespace(poll=lambda: None)
        code, body = self.call("/api/imports/start", {"label": "iPhone"})
        self.recorder.process = None
        self.assertEqual(code, 409)
        self.assertIn("Stop recording", body["error"])


if __name__ == "__main__":
    unittest.main()
