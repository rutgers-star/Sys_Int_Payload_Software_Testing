"""Hardware-free tests for result hashing, format checks and tap correlation."""

from __future__ import annotations

import contextlib
import csv
import io
import tempfile
import unittest
from pathlib import Path

import tap_event
import validate_run
import verify_run
from test_both import STREAM_FILES, write_checksums
from test_torque_sensor import CSV_HEADER


def _ue(value: int) -> str:
    code = f"{value + 1:b}"
    return "0" * (len(code) - 1) + code


def _make_960x540_sps() -> bytes:
    bits = ""
    for width, value in ((8, 66), (8, 0), (8, 30)):
        bits += f"{value:0{width}b}"
    bits += _ue(0) + _ue(0) + _ue(0) + _ue(1) + _ue(1) + "0"
    bits += _ue(59) + _ue(33) + "1" + "1" + "1"
    bits += _ue(0) + _ue(0) + _ue(0) + _ue(2) + "0"
    bits += "1"  # rbsp_stop_one_bit
    bits += "0" * ((8 - len(bits) % 8) % 8)
    payload = bytes(int(bits[i:i + 8], 2) for i in range(0, len(bits), 8))
    return b"\x00\x00\x00\x01\x67" + payload


class QualityToolTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.folder = Path(self.temp.name)
        self._write_fixtures()

    def tearDown(self) -> None:
        self.temp.cleanup()

    def _write_fixtures(self) -> None:
        with (self.folder / "torque_sensor.csv").open("w", newline="") as target:
            writer = csv.writer(target)
            writer.writerow(CSV_HEADER)
            for i in range(8):
                values = [f"2026-12-01T00:00:{i:02d}+00:00", i / 10, i / 10, i / 10,
                          i, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 25]
                if i == 5:
                    values[9] = 1.0  # fx step
                writer.writerow(values)
        video = _make_960x540_sps() + b"\x00\x00\x00\x01\x68\x80" \
            + b"\x00\x00\x00\x01\x65\x80"
        (self.folder / "camera.h264").write_bytes(video)
        (self.folder / "camera_pts.txt").write_text(
            "# timecode format v2\n0.000\n41.667\n83.333\n")
        (self.folder / "camera_frames.csv").write_text(
            "frame_index,pts_ms,utc_time,monotonic_s,met_s\n"
            "0,0,2026-12-01T00:00:00.458333+00:00,0.458333,0.458333\n"
            "1,41.667,2026-12-01T00:00:00.500000+00:00,0.500000,0.500000\n"
            "2,83.333,2026-12-01T00:00:00.541667+00:00,0.541667,0.541667\n")

    def test_checksum_manifest_passes_and_detects_changes(self) -> None:
        for name in STREAM_FILES:
            self.assertTrue((self.folder / name).is_file())
        write_checksums(self.folder)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(verify_run.verify(self.folder), 0)
        with (self.folder / "camera.h264").open("ab") as video:
            video.write(b"changed")
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(verify_run.verify(self.folder), 1)

    def test_format_checks_accept_valid_fixtures_and_reject_bad_header(self) -> None:
        report = validate_run.Results()
        self.assertTrue(validate_run.check_data_format(report, self.folder))
        self.assertEqual(report.failed, 0)
        csv_path = self.folder / "torque_sensor.csv"
        lines = csv_path.read_text().splitlines()
        lines[0] = lines[0].replace("met_s", "mission_time")
        csv_path.write_text("\n".join(lines) + "\n")
        report = validate_run.Results()
        self.assertFalse(validate_run.check_data_format(report, self.folder))
        self.assertGreater(report.failed, 0)

    def test_h264_sps_resolution_is_parsed(self) -> None:
        nals = validate_run._annexb_nals((self.folder / "camera.h264").read_bytes())
        sps = next(nal for nal in nals if nal[0] & 0x1F == 7)
        self.assertEqual(validate_run._sps_resolution(sps), (960, 540))

    def test_tap_event_correlates_to_nearest_camera_frame(self) -> None:
        event = tap_event.find_event(self.folder, baseline_window_s=1.0)
        frame, delta = tap_event.nearest_frame(self.folder, event["met_s"])
        self.assertEqual(event["axis"], "fx")
        self.assertEqual(event["met_s"], 0.5)
        self.assertAlmostEqual(frame["met_s"], 0.5)
        self.assertAlmostEqual(delta * 1000, 0, places=2)


if __name__ == "__main__":
    unittest.main()
