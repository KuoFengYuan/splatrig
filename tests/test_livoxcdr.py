# SPDX-License-Identifier: MIT
"""Serialized Livox frames read without rclpy, against the per-point packers."""
from collections import Counter
import struct
from types import SimpleNamespace
import unittest

from splatrig.glim import pack_timed_points
from splatrig.liveslam import MAP_POINT, cloud_bytes
from splatrig.rosview import pack_points

try:
    import numpy  # noqa: F401
    from splatrig import livoxcdr
except ImportError:  # the offline core and its CI run without numpy
    livoxcdr = None


def cdr_custom_msg(points, sec=5, nanosec=7, frame_id="livox_frame", timebase=123456789,
                   lidar_id=1):
    """A CustomMsg in little-endian CDR, as rclpy hands it to a raw subscription."""
    body = bytearray()

    def pad(size):
        body.extend(b"\0" * (-len(body) % size))
    body += struct.pack("<iI", sec, nanosec)
    name = frame_id.encode() + b"\0"
    body += struct.pack("<I", len(name)) + name
    pad(8)
    body += struct.pack("<QI", timebase, len(points)) + bytes([lidar_id, 0, 0, 0])
    pad(4)
    body += struct.pack("<I", len(points))
    for point in points:
        pad(4)
        body += struct.pack("<I3f3B", *point)
    return b"\x00\x01\x00\x00" + bytes(body)


POINTS = [(0, 1.5, -2.25, 0.5, 10, 0, 1), (4167, 0.0, 0.0, 0.0, 0, 0, 2),  # no return
          (8334, 3.0, 1.0, -0.75, 255, 16, 3), (8334, 0.25, 0.0, 0.0, 7, 0, 0),
          (4100, -1.0, 2.0, 3.0, 99, 0, 1)]  # runs backwards


def objects(points):
    return [SimpleNamespace(offset_time=t, x=x, y=y, z=z, reflectivity=r, tag=tag, line=line)
            for t, x, y, z, r, tag, line in points]


@unittest.skipIf(livoxcdr is None, "numpy is not installed")
class ParseTests(unittest.TestCase):
    def test_fields_match_the_message(self):
        for name in ("livox_frame", "abc", ""):  # frame ids that leave different padding
            frame = livoxcdr.parse(cdr_custom_msg(POINTS, frame_id=name))
            self.assertEqual((frame.sec, frame.nanosec, frame.frame_id, frame.timebase,
                              frame.lidar_id), (5, 7, name, 123456789, 1))
            self.assertEqual([tuple(p.item()) for p in frame.points],
                             [tuple(p) for p in POINTS])

    def test_packing_matches_the_per_point_code(self):
        frame = livoxcdr.parse(cdr_custom_msg(POINTS))
        self.assertEqual(livoxcdr.timed_points(frame.points), pack_timed_points(objects(POINTS)))
        self.assertEqual(livoxcdr.view_points(frame.points), pack_points(objects(POINTS)))
        offsets = [p[0] for p in POINTS]
        steps = Counter(b - a for a, b in zip(offsets, offsets[1:]))
        self.assertEqual(livoxcdr.offset_steps(frame.points), (steps, True))

    def test_empty_short_and_wrong_endianness(self):
        frame = livoxcdr.parse(cdr_custom_msg([]))
        self.assertEqual(len(frame.points), 0)
        self.assertEqual(livoxcdr.timed_points(frame.points), (b"", 0))
        self.assertEqual(livoxcdr.offset_steps(frame.points), (Counter(), False))
        with self.assertRaises(ValueError):
            livoxcdr.parse(cdr_custom_msg(POINTS)[:-3])
        with self.assertRaises(ValueError):
            livoxcdr.parse(b"\x00\x00\x00\x00" + cdr_custom_msg(POINTS)[4:])


class CloudBytesTests(unittest.TestCase):
    def cloud(self, fields, step, records):
        return SimpleNamespace(
            fields=[SimpleNamespace(name=n, offset=o, datatype=7) for n, o in fields],
            point_step=step, data=b"".join(records))

    def test_glim_layout_is_copied_and_others_are_repacked(self):
        points = [(1.0, 2.0, 3.0, 4.0), (-1.0, 0.5, 0.25, 0.0)]
        glim = self.cloud([("x", 0), ("y", 4), ("z", 8), ("intensity", 12)], 16,
                          [MAP_POINT.pack(*p) for p in points])
        self.assertEqual(cloud_bytes(glim), glim.data)
        padded = self.cloud([("x", 0), ("y", 4), ("z", 8)], 20,
                            [struct.pack("<3f8x", *p[:3]) for p in points])
        self.assertEqual(list(MAP_POINT.iter_unpack(cloud_bytes(padded))),
                         [(*p[:3], 0.0) for p in points])


if __name__ == "__main__":
    unittest.main()
