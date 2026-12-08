# SPDX-License-Identifier: MIT
import json
from pathlib import Path
import struct
import tempfile
import unittest
import zlib

from splatrig.datagrams import (Counts, DatagramCapture, HEADER, import_datagrams, messages,
                                receive_offset)
from splatrig.pipeline import BagCapture, camera_start, capture_source
from splatrig.pointlog import iter_points
from splatrig.session import read_json, read_jsonl

PER_PACKET = 96
TIME_INTERVAL = 4750       # 0.1 us units for the whole datagram, as a Mid-360S sends
INTERVAL = 4947            # ns from one point to the next: 475000 // 96
PACKET_PERIOD = 480_000
START = 7_761_620_382_410  # a device clock counting from power-on
RECORDER_MINUS_LIDAR = 998_126_044_532_886


def data_header(length, interval, samples, counter, data_type, time_type, timestamp, body):
    crc = zlib.crc32(struct.pack("<Q", timestamp) + body) if data_type == 0 else 0
    return HEADER.pack(0, length, interval, samples, counter & 0xFFFF, 0, data_type, time_type,
                       bytes(12), crc, timestamp)


def point_datagram(counter, timestamp, *, time_type=0, data_type=1, samples=PER_PACKET):
    """Points on a line in x; every seventh is a no-return at the origin."""
    record = struct.Struct("<iiiBB" if data_type == 1 else "<hhhBB")
    unit = 1 if data_type == 1 else 10  # millimeters per coordinate unit
    body = b"".join(
        record.pack(0, 0, 0, 0, 0) if index % 7 == 0 else
        record.pack((1000 + 10 * index) // unit, -2000 // unit, 500 // unit, index % 200, index % 3)
        for index in range(samples))
    return data_header(HEADER.size + len(body), TIME_INTERVAL, samples, counter, data_type,
                       time_type, timestamp, body) + body


def imu_datagram(counter, timestamp, *, time_type=0, gyro=(0.001, -0.002, 0.0),
                 accel=(0.02, 0.05, 0.99)):
    body = struct.pack("<6f", *gyro, *accel)
    return data_header(HEADER.size + len(body), 0, 1, counter, 0, time_type, timestamp, body) + body


def recording(seconds=1.0, *, skip_points=(), transit_ns=250_000, clock=RECORDER_MINUS_LIDAR):
    """Datagrams of a LiDAR at 2083 point and 200 IMU datagrams a second, in arrival order."""
    items = []
    for index in range(int(seconds * 1e9) // PACKET_PERIOD):
        if index not in skip_points:
            time = START + index * PACKET_PERIOD
            items.append((time + clock + transit_ns + (index % 5) * 20_000, "point",
                          point_datagram(index, time)))
    for index in range(int(seconds * 200)):
        time = START + 3_000_000 + index * 5_000_000
        items.append((time + clock + transit_ns + (index % 3) * 30_000, "imu",
                      imu_datagram(index, time)))
    return [(kind, receive, payload) for receive, kind, payload in sorted(items)]


class FramesTest(unittest.TestCase):
    def test_point_datagrams_become_driver_frames(self):
        counts = Counts()
        found = [(topic, receive, message)
                 for topic, receive, message in messages(recording(0.35), counts=counts)
                 if topic == "/livox/lidar"]
        # 100 ms holds 209 datagrams 480 us apart; the 210th opens the next frame.
        self.assertEqual([len(m.points) for _, _, m in found], [209 * 96, 209 * 96, 209 * 96, 102 * 96])
        self.assertEqual([m.timebase for _, _, m in found],
                         [START + n * 209 * PACKET_PERIOD for n in range(4)])
        first = found[0][2]
        self.assertEqual((first.header.stamp.sec, first.header.stamp.nanosec),
                         (START // 10**9, START % 10**9))
        self.assertEqual(first.header.frame_id, "livox_frame")
        point = first.points[96 + 5]  # sixth point of the second datagram
        self.assertEqual(point.offset_time, PACKET_PERIOD + 5 * INTERVAL)
        self.assertAlmostEqual(point.x, 1.05)
        self.assertAlmostEqual(point.y, -2.0)
        self.assertAlmostEqual(point.z, 0.5)
        self.assertEqual((point.reflectivity, point.tag, point.line), (5, 2, 1))
        self.assertEqual((first.points[0].x, first.points[0].y, first.points[0].z), (0, 0, 0))
        # A frame is published when the datagram after it arrives, so times only go up.
        receives = [receive for _, receive, _ in messages(recording(0.35))]
        self.assertEqual(receives, sorted(receives))
        self.assertEqual(counts.report()["point"],
                         {"datagrams": 729, "lost_by_counter": 0, "malformed": 0,
                          "checksum_invalid": 0, "timestamps_not_increasing": 0, "data_types": [1]})

    def test_imu_datagrams_keep_device_time_and_g(self):
        found = [m for topic, _, m in messages(recording(0.1), points=False)]
        self.assertEqual(len(found), 20)
        time = START + 3_000_000 + 5_000_000
        self.assertEqual((found[1].header.stamp.sec, found[1].header.stamp.nanosec),
                         (time // 10**9, time % 10**9))
        self.assertAlmostEqual(found[1].linear_acceleration.z, 0.99, places=6)
        self.assertAlmostEqual(found[1].angular_velocity.y, -0.002, places=6)

    def test_sixteen_bit_points_are_centimeters(self):
        frame = next(m for _, _, m in messages([("point", 0, point_datagram(0, START, data_type=2))]))
        self.assertAlmostEqual(frame.points[5].x, 1.05, places=6)
        self.assertAlmostEqual(frame.points[5].z, 0.5, places=6)

    def test_what_did_not_arrive_or_cannot_be_used_is_counted(self):
        items = recording(0.3, skip_points=set(range(100, 150)))
        late = point_datagram(700, START)  # a datagram from the past
        broken = bytearray(imu_datagram(900, START + 10**9))
        broken[-1] ^= 0xFF
        items += [("point", 0, late), ("imu", 0, bytes(broken)), ("imu", 0, b"short"),
                  ("status", 0, b"\xaa not a data datagram")]
        counts = Counts()
        frames = [m for topic, _, m in messages(items, counts=counts) if topic == "/livox/lidar"]
        report = counts.report()
        self.assertEqual(report["point"]["lost_by_counter"], 50 + (700 - 625))
        self.assertEqual(report["point"]["timestamps_not_increasing"], 1)
        self.assertEqual(report["point"]["datagrams"], 625 - 50)
        self.assertEqual(report["imu"]["checksum_invalid"], 1)
        self.assertEqual(report["imu"]["malformed"], 1)
        # The hole leaves its frame short; no point is invented for it.
        self.assertEqual(sum(len(m.points) for m in frames), (625 - 50) * 96)

    def test_a_changed_time_source_is_refused(self):
        items = [("point", 0, point_datagram(0, START)),
                 ("point", 0, point_datagram(1, START + PACKET_PERIOD, time_type=1))]
        with self.assertRaisesRegex(ValueError, "changed its time source"):
            list(messages(items))

    def test_spherical_points_are_refused(self):
        payload = bytearray(point_datagram(0, START))
        payload[10] = 3
        with self.assertRaisesRegex(ValueError, "data type 3"):
            list(messages([("point", 0, bytes(payload))]))

    def test_the_recorder_clock_is_compared_by_the_quickest_datagram(self):
        self.assertEqual(receive_offset(recording(0.1)), RECORDER_MINUS_LIDAR + 250_000)
        with self.assertRaisesRegex(ValueError, "No LiDAR datagram"):
            receive_offset([("status", 0, b"")])


class RecordingTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.root = Path(self.folder.name)

    def tearDown(self):
        self.folder.cleanup()

    def test_datagrams_become_a_lidar_recording_on_the_device_clock(self):
        source = self.root / "scan"
        source.mkdir()
        offset = receive_offset(recording(0.5))
        items = [(kind, receive - offset, payload) for kind, receive, payload in
                 recording(0.5, skip_points={300, 301})]
        report = import_datagrams(items, self.root / "lidar", source)
        self.assertEqual(report, read_json(self.root / "lidar/recording.json"))
        self.assertEqual(report["clock"]["status"], "device_power_on")
        self.assertEqual(report["clock"]["time_type"], 0)
        self.assertFalse(report["provisional"])
        self.assertEqual(report["source"], {"datagrams": str(source.resolve())})
        self.assertEqual(report["datagrams"]["point"]["lost_by_counter"], 2)
        self.assertEqual(report["datagrams"]["imu"]["datagrams"], 100)
        packets = 1041 - 2
        returned = packets * 96 - packets * 14  # 14 of every 96 points are no-returns
        self.assertEqual(report["lidar"]["points_written"], returned)
        self.assertEqual(report["lidar"]["no_return_excluded"], packets * 14)
        self.assertEqual(report["lidar"]["frames"], 5)
        self.assertEqual(report["imu"]["linear_acceleration_unit"], "g")
        self.assertAlmostEqual(report["imu"]["rate_hz"], 200.0, places=3)
        # Receive times were moved into the LiDAR clock, so the latency is transit jitter.
        self.assertLess(report["imu"]["receive_latency_ms"]["p99"], 0.1)
        points = list(iter_points(self.root / "lidar/points.bin"))
        self.assertEqual(points[0][0], START + INTERVAL)  # the first point is a no-return
        self.assertEqual(points[-1][0], START + 1040 * PACKET_PERIOD + 95 * INTERVAL)
        self.assertEqual(report["time_range_ns"], [points[0][0], points[-1][0]])
        self.assertAlmostEqual(points[0][1], 1.01, places=6)
        imu = list(read_jsonl(self.root / "lidar/imu.jsonl"))
        self.assertEqual(imu[0]["timestamp_ns"], START + 3_000_000)

    def test_a_datagram_capture_is_a_capture_source(self):
        folder = self.root / "scan"
        folder.mkdir()
        capture = DatagramCapture(folder, lambda: iter(recording(0.2)), camera_start_ns=START,
                                  start_method="a test", media=["100GOPRO/GS010001.360"])
        self.assertIs(capture_source(capture), capture)
        self.assertEqual(sum(1 for _ in capture.messages(points=False)), 40)
        self.assertEqual({topic for topic, _, _ in capture.messages()}, {"/livox/lidar", "/livox/imu"})
        report = capture.import_lidar(self.root / "lidar")
        self.assertEqual(report["lidar"]["frames"], 2)

    def test_a_capture_folder_is_read_as_a_bag_capture(self):
        folder = self.root / "20260101-000000"
        folder.mkdir()
        (folder / "capture-log.json").write_text(json.dumps({"gopro": {
            "start_ack_ns": 123, "new_media": ["100GOPRO/GS010001.360", "100GOPRO/GS010001.LRV"]}}))
        capture = capture_source(folder)
        self.assertIsInstance(capture, BagCapture)
        self.assertEqual((capture.folder, capture.camera_start_ns, capture.media),
                         (folder.resolve(), 123, ["100GOPRO/GS010001.360"]))
        self.assertEqual(capture.start_method, "record-command acknowledgement")


class CameraStartTest(unittest.TestCase):
    """A phone recording's video is confirmed by the gyro fit, or the recording is refused."""

    def setUp(self):
        self.phone = DatagramCapture(Path("."), lambda: iter(()), camera_start_ns=1_000,
                                     start_method="phone acknowledgement")
        self.console = BagCapture.__new__(BagCapture)
        self.console.camera_start_ns = 1_000
        self.video = Path("work/media/GS010088.360")

    def test_a_good_fit_sets_the_camera_start(self):
        start, method, report = camera_start(
            self.phone, {"offset_ns": 1_098, "magnitude_correlation": 0.999}, self.video, 0.9, True)
        self.assertEqual((start, method), (1_098, "gyro |w| correlation"))
        self.assertEqual(report, {"offset_ns": 1_098, "magnitude_correlation": 0.999})

    def test_a_weak_fit_falls_back_only_when_allowed(self):
        weak = {"offset_ns": 5_000, "magnitude_correlation": 0.12}
        start, method, report = camera_start(self.console, weak, self.video, 0.9, False)
        self.assertEqual((start, method), (1_000, "record-command acknowledgement"))
        self.assertIn("too low", report["unused"])
        with self.assertRaisesRegex(ValueError, r"video GS010088\.360 does not follow this scan's "
                                    r"motion \(gyro correlation 0\.12, needs 0\.90\)\. It may be "
                                    r"another recording with the same name"):
            camera_start(self.phone, weak, self.video, 0.9, True)

    def test_a_failed_fit_is_refused_when_required(self):
        failure = ValueError("GS010088.360: no gyroscope stream")
        start, _, report = camera_start(self.console, failure, self.video, 0.9, False)
        self.assertEqual((start, report), (1_000, {"unused": "GS010088.360: no gyroscope stream"}))
        with self.assertRaisesRegex(ValueError, r"cannot be timed against this scan "
                                    r"\(GS010088\.360: no gyroscope stream\)"):
            camera_start(self.phone, failure, self.video, 0.9, True)

    def test_only_datagram_recordings_require_the_fit(self):
        self.assertTrue(DatagramCapture.clock_fit_required)
        self.assertFalse(getattr(BagCapture, "clock_fit_required", False))


if __name__ == "__main__":
    unittest.main()
