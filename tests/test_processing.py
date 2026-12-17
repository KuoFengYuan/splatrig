# SPDX-License-Identifier: MIT
"""Calibration and dataset jobs started from the live console."""
from http.server import ThreadingHTTPServer
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request

from splatrig.library import Library
from splatrig.live import Camera, LidarState, Recorder, make_handler
from splatrig.processing import Processor, camera_offset, unique_folder

FAKE_BAG = [sys.executable, "-c", "import signal, sys, time\n"
            "signal.signal(signal.SIGINT, lambda *a: sys.exit(0))\ntime.sleep(60)"]


def capture(root: Path, name: str, seconds=30.0, video=True, mtime=None):
    folder = root / name
    folder.mkdir(parents=True)
    log = {"lidar": {"started_ns": 10**18, "stopped_ns": 10**18 + int(seconds * 1e9)},
           "gopro": {"new_media": ["100GOPRO/GS010040.360"] if video else []}}
    (folder / "capture-log.json").write_text(json.dumps(log))
    if mtime:
        os.utime(folder, (mtime, mtime))
    return folder


class FakeJobs:
    """Stand-ins for calibrate_capture/process_capture that report progress."""

    def __init__(self):
        self.release = threading.Event()
        self.release.set()
        self.calls = []
        self.measured = None

    def calibrate(self, capture, output, *, gopro_host=None, progress=None):
        self.calls.append(("calibrate", capture.name, output.name, gopro_host))
        progress("video")
        self.release.wait(5)
        progress("fit")
        output.mkdir()
        report = {"magnitude_correlation": 0.99831, "residual_ratio": 0.0445,
                  "weak_axis": False, "offset_vs_command_ack_ms": 95.83,
                  "camera_offset_m": self.measured}
        (output / "calibration.json").write_text(json.dumps(report))
        return report

    def process(self, capture, output, *, calibration, camera_offset, gopro_host=None,
                progress=None):
        self.calls.append(("dataset", capture.name, output.name, calibration.name,
                           camera_offset))
        for stage in ("lidar", "slam", "video"):
            progress(stage)
        self.release.wait(5)
        if capture.name.endswith("broken"):
            raise ValueError("Expected one new MAX2 .360 file, found []")
        output.mkdir()
        return {"dataset": str(output / "dataset"), "provisional": True,
                "steps": {"dataset": {"frames": 45, "voxel_points": 22973},
                          "keyframes": {"selected": 9, "too_fast": 128},
                          "masks": {"masks": 45, "people": {
                              "masks": 0, "skipped": "set SPLATRIG_TORCH_PYTHON"}}}}


def wait(processor):
    deadline = time.monotonic() + 5
    while processor.busy() and time.monotonic() < deadline:
        time.sleep(0.01)
    return processor.status()["job"]


class ProcessorTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        base = Path(self.temporary.name)
        self.captures, self.root = base / "captures", base / "runs"
        self.jobs = FakeJobs()
        self.mounts = []
        self.processor = Processor(self.captures, self.root, "172.20.0.51",
                                   calibrate=self.jobs.calibrate, process=self.jobs.process,
                                   on_mount=lambda path, offset: self.mounts.append((path, offset)))

    def tearDown(self):
        self.jobs.release.set()
        wait(self.processor)
        self.temporary.cleanup()

    def test_offsets_names_and_unique_outputs(self):
        self.assertEqual(camera_offset([0, 0, 0.083]), (0.0, 0.0, 0.083))
        for bad in ([0, 0], [0, 0, 3], [0, 0, float("nan")], [True, 0, 0], "0 0 0", None):
            with self.assertRaises(ValueError):
                camera_offset(bad)
        capture(self.captures, "capture-a")
        (self.captures / "not-a-capture").mkdir()
        for bad in ("../runs", "", "capture-missing", "not-a-capture", 5, ".hidden"):
            with self.assertRaises(ValueError):
                self.processor.capture(bad)
        self.root.mkdir()
        (self.root / "scan").mkdir()
        (self.root / ".scan-2-work").mkdir()
        self.assertEqual(unique_folder(self.root, "scan").name, "scan-3")
        self.assertEqual(unique_folder(self.root, "other").name, "other")

    def test_captures_newest_first(self):
        capture(self.captures, "capture-old", 12.04, video=False, mtime=1000)
        capture(self.captures, "capture-new", 34.9, mtime=2000)
        (self.captures / "stray").mkdir()
        self.assertEqual(self.processor.list_captures(), [
            {"name": "capture-new", "duration_s": 34.9, "video": ["100GOPRO/GS010040.360"],
             "finished": True},
            {"name": "capture-old", "duration_s": 12.0, "video": [], "finished": True}])

    def test_calibrate_then_dataset_and_settings_survive_a_restart(self):
        capture(self.captures, "capture-rot")
        capture(self.captures, "capture-scan")
        with self.assertRaisesRegex(ValueError, "No calibration yet"):
            self.processor.start("dataset", "capture-scan", [0, 0, 0.083])
        self.jobs.release.clear()
        status = self.processor.start("calibrate", "capture-rot")
        self.assertEqual(status["job"]["stages"], ["video", "fit"])
        with self.assertRaisesRegex(ValueError, "already waiting"):
            self.processor.start("calibrate", "capture-rot")
        deadline = time.monotonic() + 5  # the job thread reports its first step
        while self.processor.status()["job"]["stage"] is None and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.processor.status()["job"]["stage"], "video")
        self.jobs.release.set()
        job = wait(self.processor)
        self.assertIsNone(job["error"])
        self.assertEqual(job["result"]["correlation"], 0.9983)
        calibration = self.root / "calibration-capture-rot" / "calibration.json"
        self.assertEqual(job["result"]["calibration"], str(calibration))
        self.assertEqual(self.mounts[-1], (calibration, (0.0, 0.0, 0.0)))
        status = self.processor.status()
        self.assertEqual(status["calibration"]["name"], "calibration-capture-rot")
        self.assertEqual(status["calibration"]["correlation"], 0.9983)

        self.processor.start("dataset", "capture-scan", [0, 0, 0.083])
        job = wait(self.processor)
        self.assertEqual(job["result"], {
            "dataset": str(self.root / "capture-scan" / "dataset"), "images": 45,
            "points": 22973, "keyframes": 9, "too_fast": 128, "masks": 45, "people": False,
            "mask_note": "set SPLATRIG_TORCH_PYTHON", "provisional": True,
            "quality": job["result"]["quality"]})
        self.assertEqual([level for level, _ in job["result"]["quality"]], ["warn", ""])
        self.assertIn("Only 9 photo positions", job["result"]["quality"][0][1])
        self.assertEqual(self.jobs.calls[-1], ("dataset", "capture-scan", "capture-scan",
                                               "calibration.json", (0.0, 0.0, 0.083)))
        self.assertEqual(self.mounts[-1], (calibration, (0.0, 0.0, 0.083)))
        # A second run of the same capture never overwrites the first.
        self.processor.start("dataset", "capture-scan")
        self.assertEqual(wait(self.processor)["output"], str(self.root / "capture-scan-2"))
        restarted = Processor(self.captures, self.root)
        self.assertEqual(restarted.calibration(), calibration)
        self.assertEqual(restarted.settings["camera_offset"], [0.0, 0.0, 0.083])

    def test_measured_offset_is_filled_in_and_passed_as_measured(self):
        capture(self.captures, "capture-rot")
        capture(self.captures, "capture-scan")
        self.jobs.measured = [-0.081, 0.0199, 0.0816]
        self.processor.start("calibrate", "capture-rot")
        wait(self.processor)
        self.assertEqual(self.processor.settings["camera_offset"], [-0.081, 0.0199, 0.0816])
        self.processor.start("dataset", "capture-scan", [-0.081, 0.0199, 0.0816])
        wait(self.processor)
        self.assertIsNone(self.jobs.calls[-1][4])  # recorded as measured, not hand-entered
        self.processor.start("dataset", "capture-scan", [0, 0, 0.1])
        wait(self.processor)
        self.assertEqual(self.jobs.calls[-1][4], (0.0, 0.0, 0.1))

    def test_jobs_queue_and_report_when_finished(self):
        capture(self.captures, "capture-rot")
        capture(self.captures, "capture-a")
        capture(self.captures, "capture-b")
        finished = []
        self.processor.on_finish = lambda job: finished.append((job["kind"], job["capture"]))
        self.processor.start("calibrate", "capture-rot")
        wait(self.processor)
        self.jobs.release.clear()
        self.processor.start("dataset", "capture-a")
        status = self.processor.start("dataset", "capture-b")
        self.assertEqual(status["queue"], [{"kind": "dataset", "capture": "capture-b"}])
        with self.assertRaisesRegex(ValueError, "already waiting"):
            self.processor.start("dataset", "capture-b")
        self.processor.start("calibrate", "capture-b")
        self.processor.unqueue("capture-b")
        self.assertEqual(self.processor.status()["queue"], [])
        self.processor.start("dataset", "capture-b")
        self.jobs.release.set()
        deadline = time.monotonic() + 5
        while len(finished) < 3 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(finished, [("calibrate", "capture-rot"), ("dataset", "capture-a"),
                                    ("dataset", "capture-b")])

    def test_failure_is_reported_and_settings_unchanged(self):
        capture(self.captures, "capture-rot")
        capture(self.captures, "capture-broken")
        self.processor.start("calibrate", "capture-rot")
        wait(self.processor)
        mounts = len(self.mounts)
        self.processor.start("dataset", "capture-broken", [0.1, 0, 0])
        job = wait(self.processor)
        self.assertEqual(job["error"], "Expected one new MAX2 .360 file, found []")
        self.assertEqual(job["stage"], "video")
        self.assertIsNone(job["result"])
        self.assertEqual(self.processor.settings["camera_offset"], [0.0, 0.0, 0.0])
        self.assertEqual(len(self.mounts), mounts)
        self.assertIsNone(self.processor.interrupted())

    def test_interrupted_message_names_the_work_folder(self):
        capture(self.captures, "capture-rot")
        self.jobs.release.clear()
        self.processor.start("calibrate", "capture-rot")
        note = self.processor.interrupted()
        self.assertIn("nothing was published", note)
        self.assertIn(".calibration-capture-rot-work", note)

    def test_default_project_inherits_the_mount_and_writes_only_new_results(self):
        home = self.captures.parent
        project = home / "project"
        root = project / "runs"
        old = home / "splatrig-runs"
        calibration = old / "calibration-rotation-2/calibration.json"
        calibration.parent.mkdir(parents=True)
        calibration.write_text("{}")
        stored = json.dumps({"camera_offset": [0, 0, 0.1], "calibration": str(calibration),
                             "training": {"iterations": 1200}})
        (old / "console.json").write_text(stored)
        capture(self.captures, "rotation")
        capture(self.captures, "scan")
        with patch.dict(os.environ, HOME=str(home), SPLATRIG_REPO=str(project)):
            self.assertIsNone(Processor(self.captures, home / "custom").calibration())
            self.assertIsNone(Processor(home / "other", root).calibration())
            processor = Processor(self.captures, root, process=self.jobs.process)
            self.assertEqual(processor.calibration(), calibration)
            self.assertEqual(processor.training["iterations"], 1200)
            self.assertEqual(processor.settings["camera_offset"], [0, 0, 0.1])
            entry = Library(self.captures, root).entry("rotation", calibration=calibration)
            self.assertTrue(entry["current_calibration"])
            processor.start("dataset", "scan", [0, 0, 0.2])
            job = wait(processor)
            self.assertIsNone(job["error"])
            self.assertEqual(Path(job["output"]), root / "scan")
            self.assertTrue((root / "console.json").is_file())
            self.assertEqual(Processor(self.captures, root).settings["camera_offset"], [0, 0, 0.2])
            self.assertEqual((old / "console.json").read_text(), stored)
            self.assertFalse((old / "scan").exists())

    def test_unreadable_settings_start_empty(self):
        self.root.mkdir()
        (self.root / "console.json").write_text("{not json")
        self.assertEqual(Processor(self.captures, self.root).settings,
                         {"calibration": None, "camera_offset": [0.0, 0.0, 0.0]})
        (self.root / "console.json").write_text(json.dumps(
            {"calibration": str(self.root / "gone.json"), "camera_offset": [0, 0, 0.1]}))
        self.assertEqual(Processor(self.captures, self.root).settings,
                         {"calibration": None, "camera_offset": [0.0, 0.0, 0.1]})


class EndpointTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        base = Path(self.temporary.name)
        self.captures = base / "captures"
        capture(self.captures, "capture-rot")
        self.jobs = FakeJobs()
        self.processor = Processor(self.captures, base / "runs", calibrate=self.jobs.calibrate,
                                   process=self.jobs.process)
        self.recorder = Recorder(self.captures, Camera(None), command=FAKE_BAG)
        handler = make_handler(LidarState(), Camera(None), self.recorder,
                               processor=self.processor)
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.base = f"http://127.0.0.1:{self.server.server_address[1]}"

    def tearDown(self):
        self.jobs.release.set()
        wait(self.processor)
        if self.recorder.process:
            self.recorder.stop()
        self.server.shutdown()
        self.server.server_close()
        self.temporary.cleanup()

    def call(self, path, data=None, method=None, raw=None):
        body = raw if raw is not None else (json.dumps(data).encode() if data is not None else None)
        request = urllib.request.Request(self.base + path, data=body,
                                         method=method or ("POST" if body is not None else "GET"),
                                         headers={"X-SplatRig": "1",
                                                  "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                return response.status, json.loads(response.read())
        except urllib.error.HTTPError as error:
            with error:
                return error.code, json.loads(error.read())

    def test_status_captures_and_jobs(self):
        code, status = self.call("/api/status")
        self.assertEqual(status["process"]["job"], None)
        self.assertEqual(self.call("/api/captures")[1][0]["name"], "capture-rot")
        self.assertEqual(self.call("/api/process/dataset", {"capture": "capture-rot"})[0], 409)
        self.assertEqual(self.call("/api/process/calibrate", {"capture": "../etc"})[0], 409)
        self.assertEqual(self.call("/api/process/calibrate", raw=b"[1]")[0], 409)
        self.assertEqual(self.call("/api/process/calibrate", raw=b"x" * 5000)[0], 409)
        self.jobs.release.clear()
        code, body = self.call("/api/process/calibrate", {"capture": "capture-rot"})
        self.assertEqual((code, body["job"]["kind"]), (200, "calibrate"))
        code, body = self.call("/api/record/start", method="POST")
        self.assertEqual((code, body["error"]), (409, "Processing is running; record after it finishes"))
        self.jobs.release.set()
        wait(self.processor)
        self.assertEqual(self.call("/api/status")[1]["process"]["calibration"]["correlation"],
                         0.9983)
        self.assertEqual(self.call("/api/record/start", method="POST")[0], 200)
        code, body = self.call("/api/process/calibrate", {"capture": "capture-rot"})
        self.assertEqual((code, body["error"]), (409, "Stop recording before processing"))
        self.assertEqual(self.call("/api/record/stop", method="POST")[0], 200)

    def test_without_a_processor_the_endpoints_do_not_exist(self):
        handler = make_handler(LidarState(), Camera(None), self.recorder)
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        base, self.base = self.base, f"http://127.0.0.1:{server.server_address[1]}"
        try:
            self.assertIsNone(self.call("/api/status")[1]["process"])
            self.assertEqual(self.call("/api/captures")[0], 404)
            self.assertEqual(self.call("/api/process/calibrate", {"capture": "capture-rot"})[0], 404)
        finally:
            self.base = base
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    unittest.main()


class VoxelizeTests(unittest.TestCase):
    def test_pool_workers_drop_the_console_signal_handlers(self):
        import subprocess
        script = (
            "import multiprocessing, signal, sys\n"
            "from splatrig.session import quiet_worker\n"
            "def interrupt(signum, frame):\n"
            "    raise KeyboardInterrupt\n"
            "def handler(_):\n"
            "    return signal.getsignal(signal.SIGTERM) == signal.SIG_DFL\n"
            "signal.signal(signal.SIGTERM, interrupt)  # as the live console does\n"
            "with multiprocessing.get_context('fork').Pool(2, quiet_worker) as pool:\n"
            "    print(all(pool.map(handler, range(4))))\n")
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True,
                                env={**os.environ, "PYTHONPATH": str(Path(__file__).resolve()
                                                                     .parent.parent / "src")},
                                timeout=60)
        self.assertEqual(result.stdout.strip(), "True")
        self.assertNotIn("KeyboardInterrupt", result.stderr)

    def test_parallel_voxels_match_the_sequential_pass(self):
        import math
        import random
        from splatrig.geometry import Pose, Trajectory
        from splatrig.pointlog import PointLogWriter
        from splatrig.session import voxelize_parallel
        random.seed(3)
        trajectory = Trajectory([{"timestamp_ns": i * 100_000_000, "revision": 1,
                                  **Pose((0.1 * i, 0.02 * i, 0), (math.cos(0.05 * i), 0, 0,
                                                                   math.sin(0.05 * i))).to_dict()}
                                 for i in range(21)])
        T = Pose((0.01, 0.0, -0.05), (1, 0, 0, 0))
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "points.bin"
            with PointLogWriter(path, {"frame": "lidar"}) as writer:
                for i in range(5000):  # repeated voxels, and ties in distance
                    writer.write(i * 400_000, random.choice([1.0, 2.0]), random.uniform(-1, 1),
                                 random.uniform(-0.2, 0.2), 10, 0, 0)
            one, count = voxelize_parallel(path, trajectory, T, 0.05, workers=1)
            many, _ = voxelize_parallel(path, trajectory, T, 0.05, workers=3, min_parallel=0)
        self.assertEqual(count, 5000)
        self.assertEqual(list(one), list(many))  # same voxels, same order
        for a, b in zip(one.values(), many.values()):
            self.assertEqual(a[3:], b[3:])  # counts, colours, closest return and its time
            for x, y in zip(a[:3], b[:3]):
                self.assertAlmostEqual(x, y, places=9)
