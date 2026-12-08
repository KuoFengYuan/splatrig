# SPDX-License-Identifier: MIT
"""Camera-wide GPMF values and the lens spacing they state, from hand-built MP4 files."""
from pathlib import Path
import struct
import tempfile
import unittest

from splatrig.gpmf import settings
from splatrig.max2 import lens_baseline_m


def item(key: str, kind: str, size: int, payload: bytes) -> bytes:
    repeat = len(payload) // size
    return (key.encode() + kind.encode() + bytes([size]) + struct.pack(">H", repeat)
            + payload + b"\0" * (-len(payload) % 4))


def nest(key: str, payload: bytes) -> bytes:
    return key.encode() + b"\0\x01" + struct.pack(">H", len(payload)) + payload


def box(name: bytes, payload: bytes, large=False) -> bytes:
    if large:
        return struct.pack(">I4sQ", 1, name, 16 + len(payload)) + payload
    return struct.pack(">I4s", 8 + len(payload), name) + payload


def recording(path: Path, gpmf: bytes | None, large=False) -> Path:
    udta = box(b"FIRM", b"H24.02") + (box(b"GPMF", gpmf) if gpmf is not None else b"")
    moov = box(b"mvhd", b"\0" * 100) + box(b"trak", b"\0" * 40) + box(b"udta", udta)
    path.write_bytes(box(b"ftyp", b"mp41\0\0\0\0") + box(b"mdat", b"\x07" * 64, large)
                     + box(b"moov", moov))
    return path


def camera(shift_mm: float) -> bytes:
    return nest("DEVC", item("DVNM", "c", 1, b"Global Settings\0")
                + item("MINF", "c", 1, b"MAX2")
                + item("VRES", "L", 4, struct.pack(">II", 5888, 1920))
                + item("SHFZ", "d", 8, struct.pack(">d", shift_mm))
                + item("SHFZ", "d", 8, struct.pack(">d", 99.0)))


class SettingsTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.base = Path(self.temporary.name)

    def tearDown(self):
        self.temporary.cleanup()

    def test_reads_text_numbers_and_lists(self):
        for large in (False, True):  # the video data may use a 64-bit box size
            found = settings(recording(self.base / "a.360", camera(-34.2), large))
            self.assertEqual(found["MINF"], "MAX2")
            self.assertEqual(found["VRES"], [5888, 1920])
            self.assertAlmostEqual(found["SHFZ"], -34.2)  # the first value wins
            self.assertEqual(found["DVNM"], "Global Settings")

    def test_files_without_the_block_give_nothing(self):
        self.assertEqual(settings(recording(self.base / "plain.mp4", None)), {})
        (self.base / "short.mp4").write_bytes(b"\0\0\0\x20ftyp")
        self.assertEqual(settings(self.base / "short.mp4"), {})
        (self.base / "empty.mp4").write_bytes(b"")
        self.assertEqual(settings(self.base / "empty.mp4"), {})

    def test_lens_baseline_is_the_stated_spacing_in_metres(self):
        self.assertEqual(lens_baseline_m(recording(self.base / "a.360", camera(-34.2012))),
                         0.0342)
        self.assertEqual(lens_baseline_m(recording(self.base / "b.360", camera(34.2))), 0.0342)

    def test_lens_baseline_is_unknown_when_missing_or_implausible(self):
        self.assertIsNone(lens_baseline_m(recording(self.base / "plain.mp4", None)))
        self.assertIsNone(lens_baseline_m(self.base / "no-such-file.360"))
        for shift in (0.0, 3.0, 400.0):
            self.assertIsNone(lens_baseline_m(recording(self.base / "c.360", camera(shift))))
        words = nest("DEVC", item("SHFZ", "c", 1, b"wide"))
        self.assertIsNone(lens_baseline_m(recording(self.base / "d.360", words)))


if __name__ == "__main__":
    unittest.main()
