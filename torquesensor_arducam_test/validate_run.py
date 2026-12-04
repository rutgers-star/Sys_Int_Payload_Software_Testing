#!/usr/bin/env python3
"""Check a test_both.py / test_torque_sensor.py / test_arducam.py results folder
against RVM RevE and the payload test procedure (TP).

Checks (each prints PASS / FAIL / WARN / INFO), by RevE requirement:
  PAY-6   (TP torque steps 1, 2, 7) torque sampled at >= 5 Hz, timestamps
          strictly increasing, mean interval <= 100 ms, no gap > 200 ms, no
          invalid frames, for the full run window (500 s, FSW-6)
  PAY-9   (TP camera steps 1-4) video 960x540 at >= 24 fps, no dropped frames,
          clip length within --duration-tol of the request, camera exited
          cleanly, for the full run window (500 s, FSW-6)
  PAY-11  (TP torque step 3, --unloaded) tare offset within +-0.00007 N*m and
          3-sigma noise <= 0.00014 N*m on every torque axis;
          (TP torque step 4, --reference 0.0014) smallest load within tolerance
  PAY-12  (TP torque steps 5, 6, --reference N*m) load within max(5 %, 0.00007)
          N*m; prints a row for the torque test table. The sweep only reaches
          8.32 mN*m, below the 11.95 mN*m requirement, so PAY-12 is never shown
          as PASS here: it is closed by datasheet inspection.
  PAY-13  (TP integrated step 1) payOBC RAM >= 8 GB (default; --min-mem-gb).
          Supporting only: closed by inspection of the spec and the payOBC
          configuration record.
  Not RevE IDs: TP payload computer steps 4-7 and integrated step 6 (format
          checks, stream separation, read errors, power flags, sensor-vs-Pi
          clock drift within --drift-tol-ms, shared MET timebase, overlap).
          Checksums are verified by verify_run.py and the tap by tap_event.py.

A run shorter than the full run window prints a WARN and marks PAY-6 / PAY-9
NOT DEMONSTRATED; --full-run makes that a FAIL. The output ends with a table of
RevE ID -> PASS / FAIL / NOT DEMONSTRATED for the TP result cells.

Examples:
  python validate_run.py results/both_20261120T170000Z --unloaded --full-run
  python validate_run.py results/both_20261120T170000Z --reference 0.00756 --axis tz --direction CCW

Exit code 0 if every check passes, 1 if any fails, 2 if the folder is unusable.
NOT DEMONSTRATED alone does not fail the exit code unless --full-run is given.
"""

from __future__ import annotations

import argparse
import csv
import mmap
import json
import math
import statistics
import sys
from pathlib import Path

from test_torque_sensor import CSV_HEADER

# --- Limits from RVM RevE ---------------------------------------------------
MIN_RATE_HZ = 5.0             # RevE PAY-6: sample the MSS and LSS at not less than 5 Hz
MIN_FPS = 24.0                # RevE PAY-9: not less than 24 fps ...
MIN_WIDTH, MIN_HEIGHT = 960, 540  # ... at not less than 960 x 540
FULL_RUN_WINDOW_S = 500.0     # "full run window" of PAY-6 / PAY-9 (FSW-6)
DEFAULT_MIN_MEM_GB = 8.0      # RevE PAY-13: payOBC RAM not less than 8 GB
PAY11_RESOLUTION_NM = 0.00076  # RevE PAY-11: noise-free resolution < 0.76 mN*m (datasheet)
PAY12_RANGE_NM = 0.01195      # RevE PAY-12: range not less than 11.95 mN*m (datasheet)

# --- Limits from the payload TP, not from RevE -------------------------------
# Torque step 7: interval and gap limits were written for the old RevD 10 Hz
# rate. Kept unchanged; they are stricter than RevE's 5 Hz needs.
MAX_MEAN_INTERVAL_S = 0.100
MAX_GAP_S = 0.200
# Torque step 3: tare offset and 3-sigma noise. Stricter than PAY-11's 0.76 mN*m.
OFFSET_TOL_NM = 0.00007
NOISE_3SIGMA_NM = 0.00014
# Torque steps 4-6: within 5 % of reading or 0.00007 N*m, whichever is larger.
REL_TOL = 0.05
SMALLEST_LOAD_NM = 0.00140    # TP torque step 4 load; other loads are steps 5-6

# --- Our own thresholds, from neither RevE nor the TP ------------------------
# Allowed sensor-clock vs Pi-clock drift over a run. Chosen as half a 10 Hz
# sample. The shared timebase (met_s) does not use the sensor clock.
DEFAULT_DRIFT_TOL_MS = 50.0

AXES = ("tx", "ty", "tz")

# RevE status of the most recent validate() call, for callers such as test_both.py.
LAST_STATUS: dict[str, str] = {}

# RevE requirement -> (TP steps, short requirement text) for the closing table.
REQUIREMENTS = {
    "PAY-6": ("Torque 1, 2, 7", "torque sampled >= 5 Hz for the full run window"),
    "PAY-9": ("Camera 1-4", "video >= 960x540 at >= 24 fps for the full run window"),
    "PAY-11": ("Torque 3, 4", "noise-free moment resolution < 0.76 mN*m"),
    "PAY-12": ("Torque 5, 6", "moment range >= 11.95 mN*m"),
    "PAY-13": ("Integrated 1", "payOBC RAM >= 8 GB"),
}


class _BitReader:
    """Read unsigned/signed Exp-Golomb values from an H.264 RBSP."""

    def __init__(self, data: bytes):
        self.data = data
        self.bit = 0

    def read(self, count: int = 1) -> int:
        if count < 0 or self.bit + count > len(self.data) * 8:
            raise ValueError("truncated SPS")
        value = 0
        for _ in range(count):
            value = (value << 1) | ((self.data[self.bit // 8] >> (7 - self.bit % 8)) & 1)
            self.bit += 1
        return value

    def ue(self) -> int:
        zeros = 0
        while self.read() == 0:
            zeros += 1
            if zeros > 31:
                raise ValueError("invalid Exp-Golomb value")
        return (1 << zeros) - 1 + (self.read(zeros) if zeros else 0)

    def se(self) -> int:
        value = self.ue()
        return (value + 1) // 2 if value & 1 else -(value // 2)


def _iter_annexb_nals(data):
    """Yield Annex-B NAL units without copying the entire video into memory."""
    current: tuple[int, int] | None = None
    pos = 0
    while True:
        found = data.find(b"\x00\x00\x01", pos)
        if found < 0:
            break
        start = found - 1 if found > 0 and data[found - 1] == 0 else found
        prefix = 4 if data[start:start + 4] == b"\x00\x00\x00\x01" else 3
        if current is not None and current[0] != start:
            begin = current[0] + current[1]
            if begin < start:
                yield data[begin:start]
        current = (start, prefix)
        pos = found + 3
    if current is not None:
        begin = current[0] + current[1]
        if begin < len(data):
            yield data[begin:]


def _annexb_nals(data: bytes) -> list[bytes]:
    """Compatibility helper used by the hardware-free tests."""
    return list(_iter_annexb_nals(data))


def _sps_resolution(nal: bytes) -> tuple[int, int]:
    """Return display width/height parsed from an SPS NAL unit."""
    if not nal or nal[0] & 0x1F != 7:
        raise ValueError("not an SPS NAL unit")
    # Remove emulation-prevention bytes to recover the RBSP.
    rbsp = bytearray()
    zeros = 0
    for byte in nal[1:]:
        if zeros >= 2 and byte == 3:
            zeros = 0
            continue
        rbsp.append(byte)
        zeros = zeros + 1 if byte == 0 else 0
    bits = _BitReader(bytes(rbsp))
    profile = bits.read(8)
    bits.read(8)  # constraint flags and reserved bits
    bits.read(8)  # level_idc
    bits.ue()     # seq_parameter_set_id
    chroma = 1
    separate_colour_plane = 0
    if profile in {100, 110, 122, 244, 44, 83, 86, 118, 128, 138, 139, 134, 135}:
        chroma = bits.ue()
        if chroma == 3:
            separate_colour_plane = bits.read()
        bits.ue()  # bit_depth_luma_minus8
        bits.ue()  # bit_depth_chroma_minus8
        bits.read()  # qpprime_y_zero_transform_bypass_flag
        if bits.read():  # seq_scaling_matrix_present_flag
            for i in range(8 if chroma != 3 else 12):
                if bits.read():
                    size = 16 if i < 6 else 64
                    last = next_scale = 8
                    for _ in range(size):
                        if next_scale:
                            next_scale = (last + bits.se() + 256) % 256
                        last = next_scale or last
    bits.ue()  # log2_max_frame_num_minus4
    pic_order = bits.ue()
    if pic_order == 0:
        bits.ue()
    elif pic_order == 1:
        bits.read()
        bits.se()
        bits.se()
        for _ in range(bits.ue()):
            bits.se()
    bits.ue()  # max_num_ref_frames
    bits.read()  # gaps_in_frame_num_value_allowed_flag
    width_mbs = bits.ue() + 1
    height_map_units = bits.ue() + 1
    frame_mbs_only = bits.read()
    if not frame_mbs_only:
        bits.read()  # mb_adaptive_frame_field_flag
    bits.read()  # direct_8x8_inference_flag
    crop = [0, 0, 0, 0]
    if bits.read():
        crop = [bits.ue() for _ in range(4)]
    width = width_mbs * 16
    height = (2 - frame_mbs_only) * height_map_units * 16
    chroma_array = 0 if separate_colour_plane else chroma
    sub_width, sub_height = {0: (1, 1), 1: (2, 2), 2: (2, 1), 3: (1, 1)}[chroma_array]
    crop_x = 1 if chroma_array == 0 else sub_width
    crop_y = (2 - frame_mbs_only) * (1 if chroma_array == 0 else sub_height)
    return width - (crop[0] + crop[1]) * crop_x, height - (crop[2] + crop[3]) * crop_y


def check_data_format(r: Results, folder: Path, require_torque: bool = True,
                      require_camera: bool = True) -> bool:
    """Check the acquisition files' CSV, Annex-B H.264 and PTS formats."""
    r.section("DAQ format checks (TP payload computer step 7)")
    ok = True
    csv_path = folder / "torque_sensor.csv"
    csv_valid = False
    if not csv_path.is_file():
        if require_torque:
            ok = r.check(False, "torque_sensor.csv is present") and ok
        else:
            r.info("torque CSV format", "not applicable; no torque stream in this folder")
    else:
        try:
            with csv_path.open(newline="", encoding="utf-8") as source:
                rows = csv.reader(source)
                header = next(rows, None)
                header_ok = header == CSV_HEADER
                ok = r.check(header_ok, "torque_sensor.csv header matches CSV_HEADER exactly",
                             f"{len(header) if header is not None else 0} columns") and ok
                row_count_ok = True
                numeric_ok = True
                data_count = 0
                for row in rows:
                    data_count += 1
                    if len(row) != len(CSV_HEADER):
                        row_count_ok = False
                        continue
                    for index, value in enumerate(row):
                        if index == 0:  # utc_time
                            continue
                        try:
                            if not math.isfinite(float(value)):
                                numeric_ok = False
                        except ValueError:
                            numeric_ok = False
                row_count_ok = row_count_ok and data_count > 0
            ok = r.check(row_count_ok, "every torque CSV row has the header column count") and ok
            ok = r.check(numeric_ok, "torque CSV numeric fields are parseable") and ok
            csv_valid = header_ok and row_count_ok and numeric_ok
        except (OSError, UnicodeError, csv.Error, StopIteration) as exc:
            ok = r.check(False, "torque_sensor.csv is readable", str(exc)) and ok

    video_path = folder / "camera.h264"
    try:
        starts_correctly = False
        has_parameter_sets = False
        resolution_ok = False
        detail = "SPS missing or invalid"
        types: set[int] = set()
        if video_path.stat().st_size:
            with video_path.open("rb") as video:
                starts_correctly = video.read(4) == b"\x00\x00\x00\x01"
                video.seek(0)
                with mmap.mmap(video.fileno(), 0, access=mmap.ACCESS_READ) as data:
                    for nal in _iter_annexb_nals(data):
                        if not nal:
                            continue
                        nal_type = nal[0] & 0x1F
                        types.add(nal_type)
                        if nal_type == 7 and not resolution_ok:
                            try:
                                width, height = _sps_resolution(nal)
                                resolution_ok = (width, height) == (960, 540)
                                detail = f"{width}x{height}"
                            except (ValueError, IndexError, KeyError) as exc:
                                detail = f"invalid SPS: {exc}"
                        if 7 in types and 8 in types:
                            has_parameter_sets = True
                            break
        ok = r.check(starts_correctly, "camera.h264 starts with a 4-byte Annex-B start code") and ok
        ok = r.check(has_parameter_sets, "camera.h264 contains SPS and PPS NAL units",
                     f"NAL types: {sorted(types)}") and ok
        ok = r.check(resolution_ok, "camera.h264 SPS resolution is 960x540", detail) and ok
    except OSError as exc:
        if require_camera:
            ok = r.check(False, "camera.h264 is readable", str(exc)) and ok
        else:
            r.info("H.264 format", "not applicable; no camera stream in this folder")

    pts_path = folder / "camera_pts.txt"
    try:
        with pts_path.open(encoding="utf-8") as source:
            pts_header_ok = source.readline().rstrip("\r\n") == "# timecode format v2"
        ok = r.check(pts_header_ok, "camera_pts.txt starts with the v2 timecode header") and ok
    except (OSError, UnicodeError) as exc:
        if require_camera:
            ok = r.check(False, "camera_pts.txt is readable", str(exc)) and ok
        else:
            r.info("camera PTS format", "not applicable; no camera stream in this folder")
    return csv_valid


class Results:
    """Prints checks and tallies them against the RevE requirement(s) in force."""

    def __init__(self) -> None:
        self.failed = 0
        self.other_failed = 0  # failures not tied to a RevE ID (format, drift, ...)
        self.active: tuple[str, ...] = ()
        self.req = {k: {"checks": 0, "failed": 0, "open": [], "notes": []} for k in REQUIREMENTS}

    def section(self, title: str, *reqs: str) -> None:
        """Start a report section; following checks count toward reqs."""
        print(f"\n{title}")
        self.active = reqs

    def check(self, ok: bool, label: str, detail: str = "") -> bool:
        print(f"  [{'PASS' if ok else 'FAIL'}] {label}" + (f" - {detail}" if detail else ""))
        if not ok:
            self.failed += 1
            if not self.active:
                self.other_failed += 1
        for k in self.active:
            self.req[k]["checks"] += 1
            if not ok:
                self.req[k]["failed"] += 1
        return ok

    @staticmethod
    def info(label: str, detail: str = "") -> None:
        print(f"  [INFO] {label}" + (f" - {detail}" if detail else ""))

    @staticmethod
    def warn(label: str, detail: str = "") -> None:
        print(f"  [WARN] {label}" + (f" - {detail}" if detail else ""))

    def not_demonstrated(self, req: str, reason: str) -> None:
        self.req[req]["open"].append(reason)

    def note(self, req: str, text: str) -> None:
        self.req[req]["notes"].append(text)

    def status(self, req: str) -> str:
        d = self.req[req]
        if d["failed"]:
            return "FAIL"
        if d["checks"] == 0 or d["open"]:
            return "NOT DEMONSTRATED"
        return "PASS"

    def summary(self) -> None:
        print("\nRVM RevE summary (for the TP result cells)")
        print(f"  {'RevE ID':<8} {'TP steps':<14} {'Result':<17} Detail")
        for k, (steps, text) in REQUIREMENTS.items():
            d, status = self.req[k], self.status(k)
            if status == "FAIL":
                detail = f"{d['failed']} of {d['checks']} check(s) failed"
            elif d["checks"] == 0:
                detail = "no check ran for this requirement in this run"
            else:
                detail = f"{d['checks']} check(s) passed"
            detail = "; ".join([detail] + d["open"] + d["notes"])
            print(f"  {k:<8} {steps:<14} {status:<17} {text}. {detail}")
        print(f"  Other TP checks (format, streams, power, drift, timebase): "
              f"{'all passed' if self.other_failed == 0 else f'{self.other_failed} failed'}")


def load_csv(path: Path) -> dict[str, list[float]]:
    cols: dict[str, list[float]] = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            for k, v in row.items():
                if k == "utc_time":
                    continue
                cols.setdefault(k, []).append(float(v))
    return cols


def load_pts(path: Path) -> list[float]:
    vals = []
    for line in path.read_text().splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            try:
                vals.append(float(line))
            except ValueError:
                pass
    return vals


def cmd_arg(cmd: list[str], flag: str) -> str | None:
    return cmd[cmd.index(flag) + 1] if flag in cmd and cmd.index(flag) + 1 < len(cmd) else None


def strictly_increasing(v: list[float]) -> bool:
    return all(b > a for a, b in zip(v, v[1:]))


def check_rate(r: Results, cols: dict[str, list[float]]) -> None:
    r.section("Torque sensor - rate and timestamps (PAY-6, TP torque steps 1, 2, 7)", "PAY-6")
    mono = cols["monotonic_s"]
    n = len(mono)
    if not r.check(n >= 2, "enough samples", f"{n} samples"):
        return
    span = mono[-1] - mono[0]
    dts = [b - a for a, b in zip(mono, mono[1:])]
    rate = (n - 1) / span if span > 0 else 0.0
    r.check(rate >= MIN_RATE_HZ, f"rate >= {MIN_RATE_HZ:g} Hz (RevE PAY-6)",
            f"{rate:.1f} Hz over {span:.1f} s ({n} samples)")
    r.check(strictly_increasing(mono), "Pi timestamps strictly increasing")
    r.check(strictly_increasing(cols["sensor_timestamp"]), "sensor frame timestamps strictly increasing")
    mean_dt = statistics.fmean(dts)
    r.check(mean_dt <= MAX_MEAN_INTERVAL_S,
            f"mean interval <= {MAX_MEAN_INTERVAL_S * 1000:.0f} ms (TP torque step 7 limit)",
            f"{mean_dt * 1000:.1f} ms")
    r.check(max(dts) <= MAX_GAP_S, f"no gap > {MAX_GAP_S * 1000:.0f} ms (TP torque step 7 limit)",
            f"largest gap {max(dts) * 1000:.1f} ms")
    over = sum(d > MAX_MEAN_INTERVAL_S for d in dts)
    r.info("intervals > 100 ms", f"{over} of {len(dts)}")
    bad = int(sum(cols["invalid"]))
    r.check(bad == 0, "no invalid frames", f"{bad} invalid")
    r.info("overrange / throttled frames",
           f"{int(sum(cols['overrange']))} / {int(sum(cols['throttled']))}")


def check_unloaded(r: Results, cols: dict[str, list[float]]) -> None:
    r.section("Torque sensor - unloaded zero offset and noise (PAY-11, TP torque step 3)", "PAY-11")
    r.info("note", "only valid if the sensor was unloaded for the whole run")
    r.info("limits", f"TP step 3 limits are checked (3-sigma <= {NOISE_3SIGMA_NM * 1000:g} mN*m), "
                     f"stricter than RevE PAY-11 (< {PAY11_RESOLUTION_NM * 1000:g} mN*m); "
                     "the RVM closes PAY-11 by datasheet inspection and this test confirms it")
    r.note("PAY-11", "TP step 3 (unloaded noise) in this run; RVM closes PAY-11 by datasheet inspection")
    for ax in AXES:
        v = cols[ax]
        mean, sd = statistics.fmean(v), statistics.pstdev(v)
        r.check(abs(mean) <= OFFSET_TOL_NM, f"{ax} offset within +-{OFFSET_TOL_NM:g} N*m",
                f"mean {mean:+.6f} N*m")
        r.check(3 * sd <= NOISE_3SIGMA_NM, f"{ax} 3-sigma noise <= {NOISE_3SIGMA_NM:g} N*m",
                f"3 sigma = {3 * sd:.6f} N*m")


def check_reference(r: Results, cols: dict[str, list[float]], ref: float, axis: str,
                    direction: str | None) -> None:
    smallest = abs(ref - SMALLEST_LOAD_NM) <= OFFSET_TOL_NM
    if smallest:
        r.section(f"Torque sensor - reference load {ref:g} N*m on {axis} (PAY-11, TP torque step 4)",
                  "PAY-11")
        r.note("PAY-11", f"TP step 4 ({ref * 1000:g} mN*m load) in this run; "
                         "RVM closes PAY-11 by datasheet inspection")
    else:
        r.section(f"Torque sensor - reference load {ref:g} N*m on {axis} (PAY-12, TP torque steps 5, 6)",
                  "PAY-12")
        r.info("tested range only", f"this load is {abs(ref) * 1000:g} mN*m and the TP sweep stops at "
               f"8.32 mN*m, below RevE PAY-12's {PAY12_RANGE_NM * 1000:g} mN*m; the RVM closes PAY-12 "
               "by datasheet inspection and this test confirms the tested range only")
        if abs(ref) < PAY12_RANGE_NM:
            r.not_demonstrated("PAY-12", f"range tested to {abs(ref) * 1000:g} mN*m only, "
                                         f"{PAY12_RANGE_NM * 1000:g} mN*m closed by datasheet inspection")
    r.info("note", "only valid if the load was held for the whole run (start/end transients skew the mean)")
    reported = statistics.fmean(cols[axis])
    err = reported - ref
    tol = max(REL_TOL * abs(ref), OFFSET_TOL_NM)
    ok = abs(err) <= tol
    pct = f"{err / ref * 100:+.2f}" if ref else "n/a"
    r.check(ok, f"mean within +-{tol:.6f} N*m of applied",
            f"reported {reported:.6f}, error {err:+.6f} N*m ({pct} %)")
    r.check(int(sum(cols["overrange"])) == 0, "no saturation (overrange) frames")
    print("  Table row: "
          f"direction={direction or '?'} applied={ref:.5f} reported={reported:.6f} "
          f"error={err:+.6f} error%={pct} within_tolerance={'YES' if ok else 'NO'}")


def check_camera(r: Results, folder: Path, run_info: dict, args: argparse.Namespace) -> None:
    r.section("Camera (PAY-9, TP camera steps 1-4)", "PAY-9")
    video, pts_path = folder / "camera.h264", folder / "camera_pts.txt"
    size = video.stat().st_size if video.exists() else 0
    r.check(size > 0, "video file present and non-empty", f"{size / 1e6:.2f} MB")
    pts = load_pts(pts_path) if pts_path.exists() else []
    if not r.check(len(pts) >= 2, "frame timestamps present", f"{len(pts)} frames"):
        return
    span = (pts[-1] - pts[0]) / 1000.0
    fps = (len(pts) - 1) / span if span > 0 else 0.0
    r.check(strictly_increasing(pts), "frame timestamps strictly increasing")
    # 1 % slack: a 24 fps clip commonly averages 23.9-24.0.
    r.check(fps >= MIN_FPS * 0.99, f"frame rate >= {MIN_FPS:g} fps (RevE PAY-9; 1 % averaging slack)",
            f"{fps:.2f} fps")
    diffs = [b - a for a, b in zip(pts, pts[1:])]
    typical = statistics.median(diffs)
    gaps = [d for d in diffs if typical > 0 and d > 1.5 * typical]
    missing = sum(round(d / typical) - 1 for d in gaps)
    r.check(not gaps, "no dropped camera frames",
            f"{missing} frame(s) missing in {len(gaps)} gap(s), longest interval "
            f"{max(diffs):.1f} ms vs typical {typical:.1f} ms")
    expected = run_info.get("duration_s", args.duration)
    if expected is None:
        r.info("clip duration", f"{span:.2f} s (no requested duration found; pass --duration)")
    else:
        r.check(abs(span - expected) <= args.duration_tol,
                f"clip length within {args.duration_tol:g} s of {expected:g} s", f"{span:.2f} s")
    cmd = run_info.get("camera_command")
    if cmd:
        w, h, fr = cmd_arg(cmd, "--width"), cmd_arg(cmd, "--height"), cmd_arg(cmd, "--framerate")
        r.check(w is not None and h is not None and int(w) >= MIN_WIDTH and int(h) >= MIN_HEIGHT,
                f"resolution >= {MIN_WIDTH}x{MIN_HEIGHT} (RevE PAY-9)", f"{w}x{h}")
        r.check(fr is not None and int(fr) >= MIN_FPS, f"configured frame rate >= {MIN_FPS:g}",
                f"{fr} fps")
        r.check(cmd_arg(cmd, "--saturation") == "0", "monochrome (--saturation 0, RevE PAY-9)",
                f"--saturation {cmd_arg(cmd, '--saturation')}")
    else:
        r.info("resolution", "no run_info.json, cannot confirm configured resolution")
    err = folder / "camera_stderr.log"
    if err.exists():
        text = err.read_text(errors="replace").lower()
        r.check("error" not in text and "failed" not in text, "camera log has no errors")


def check_system(r: Results, run_info: dict, args: argparse.Namespace) -> None:
    r.section("Payload computer and interfaces")
    s = run_info.get("system")
    min_gb = getattr(args, "min_mem_gb", None)
    if min_gb is None:
        min_gb = DEFAULT_MIN_MEM_GB
    if not s:
        r.info("computer details", "none in run_info.json (run test_both.py on the Pi)")
        r.not_demonstrated("PAY-13", "no computer details recorded")
        return
    r.info("host", f"{s.get('hostname')} - {s.get('os')} - {s.get('python_bits')}-bit Python")
    model = s.get("pi_model")
    if model:
        r.check("Raspberry Pi 4" in model, "computer is a Raspberry Pi 4", model)
    else:
        r.info("computer model", f"not reported ({s.get('machine')}): this was not run on a Pi")

    r.section(f"Payload computer RAM (PAY-13, TP integrated step 1)", "PAY-13")
    mem = s.get("mem_total_mb")
    if mem is None:
        r.info("memory", "not reported")
        r.not_demonstrated("PAY-13", "RAM not reported")
    else:
        # MemTotal is a little below the installed RAM (kernel/firmware/GPU share):
        # an 8 GB Pi 4 reports about 7.6 GB, so allow 10 %.
        need = min_gb * 1024 * 0.9
        r.check(mem >= need, f"memory >= {min_gb:g} GB (MemTotal, 10 % allowance)",
                f"{mem} MB reported, {need:.0f} MB needed")
    r.info("PAY-13 note", "supporting check only: PAY-13 is closed by inspection of the 8 GB "
                          "spec plus the payOBC configuration record")
    r.note("PAY-13", "supporting only; closed by inspection of the 8 GB spec + payOBC config record")

    r.section("Payload computer power and thermal flags")
    before, after = run_info.get("throttled_before"), run_info.get("throttled_after")
    if before is None or after is None:
        r.info("power/thermal flags", "vcgencmd not available")
        return
    b, a = int(before, 16), int(after, 16)
    r.check((a & 0x7) == 0, "no under-voltage or throttling at end of run", f"get_throttled {after}")
    r.check(((a >> 16) & ~(b >> 16) & 0xF) == 0, "no new under-voltage/throttle events during the run",
            f"before {before}, after {after}")


def check_streams(r: Results, folder: Path, run_info: dict) -> None:
    r.section("Stream separation and tagging (TP integrated step 5)")
    streams = run_info.get("streams")
    if not streams:
        r.info("stream manifest", "none in run_info.json; checking default file names only")
        streams = {"TORQUE": {"file": "torque_sensor.csv"}, "CAMERA": {"file": "camera.h264"}}
    files = [s["file"] for s in streams.values()]
    r.check(len(streams) >= 2 and len(set(files)) == len(files),
            "each stream has its own id and file", ", ".join(f"{k}={v['file']}" for k, v in streams.items()))
    for name, s in streams.items():
        p = folder / s["file"]
        r.check(p.exists() and p.stat().st_size > 0, f"{name} data stored and non-empty",
                f"{s['file']} ({p.stat().st_size if p.exists() else 0} bytes)")
    stats = run_info.get("sensor_stats")
    if stats:
        r.check(stats.get("failed_reads", 0) == 0, "no sensor interface read errors",
                f"{stats.get('failed_reads')} failed reads")
        r.info("repeated sensor frames skipped", f"{stats.get('duplicate_frames', 0)} "
               "(1-2 at the start is normal; many means the read loop is outrunning the sensor)")


def check_drift(r: Results, cols: dict[str, list[float]], args: argparse.Namespace) -> None:
    r.section("Timing drift, sensor clock vs Pi clock (TP integrated step 6)")
    r.info("shared timebase clock", "met_s in torque_sensor.csv and camera_frames.csv is taken from "
           "the Pi's monotonic clock (Python time.monotonic()), not the sensor's own timestamp, "
           "so this drift does not affect stream correlation")
    r.info("tolerance source", f"{getattr(args, 'drift_tol_ms', DEFAULT_DRIFT_TOL_MS):g} ms is our own "
           "number (half a 10 Hz sample), not an RVM or TP limit")
    mono, ts = cols["monotonic_s"], cols["sensor_timestamp"]
    span_m, span_t = mono[-1] - mono[0], ts[-1] - ts[0]
    if span_m <= 0 or span_t <= 0:
        r.info("drift", "not enough data")
        return
    ratio = span_t / span_m
    scale = 10 ** round(math.log10(ratio))   # sensor timestamps may be s, ms, us or ns
    if not 0.9 < ratio / scale < 1.1:
        r.info("drift", f"cannot infer sensor timestamp units (ratio {ratio:.4g})")
        return
    drift_ms = (ratio / scale - 1) * span_m * 1000
    tol = getattr(args, "drift_tol_ms", DEFAULT_DRIFT_TOL_MS)
    r.check(abs(drift_ms) <= tol, f"sensor clock within {tol:g} ms of the Pi clock over the run",
            f"{drift_ms:+.2f} ms over {span_m:.1f} s ({(ratio / scale - 1) * 1e6:+.0f} ppm), "
            f"sensor timestamp unit 1e{round(math.log10(scale)):d} per s")


def check_timebase(r: Results, folder: Path, cols: dict[str, list[float]], run_info: dict) -> None:
    r.section("Shared timebase, MET on the Pi monotonic clock (TP integrated step 7)")
    frames = folder / "camera_frames.csv"
    if not frames.exists() or "met_s" not in cols:
        r.info("MET alignment", "camera_frames.csv or met_s column missing (run test_both.py)")
        return
    cam = load_csv(frames)
    met_cam, met_sen = cam["met_s"], cols["met_s"]
    r.check(strictly_increasing(met_cam) and strictly_increasing(met_sen),
            "both streams have strictly increasing MET times",
            f"{len(met_sen)} sensor rows, {len(met_cam)} camera frames")
    r.check(len(met_cam) == len(load_pts(folder / "camera_pts.txt")),
            "every camera frame has a MET time")
    r.check(met_sen[0] <= met_cam[0] and met_sen[-1] >= met_cam[-1] - 0.5,
            "sensor MET range covers every camera frame",
            f"sensor {met_sen[0]:.2f}..{met_sen[-1]:.2f} s, camera {met_cam[0]:.2f}..{met_cam[-1]:.2f} s")
    r.info("camera first frame", f"{met_cam[0]:.3f} s after MET zero (camera launch); "
           "placed from first data in the file, good to roughly tens of ms")


def check_full_run(r: Results, cols: dict[str, list[float]] | None, folder: Path,
                   args: argparse.Namespace) -> None:
    """PAY-6 / PAY-9 hold "for the full run window": only PASS when the recorded
    duration is at least FULL_RUN_WINDOW_S. Shorter runs are NOT DEMONSTRATED,
    or FAIL with --full-run. No tolerance is applied to the 500 s."""
    full = getattr(args, "full_run", False)
    spans = []
    if cols and len(cols.get("monotonic_s", [])) >= 2:
        mono = cols["monotonic_s"]
        spans.append(("PAY-6", "torque sampling", "rate", mono[-1] - mono[0]))
    pts_path = folder / "camera_pts.txt"
    pts = load_pts(pts_path) if pts_path.exists() else []
    if len(pts) >= 2:
        spans.append(("PAY-9", "camera recording", "resolution/frame rate", (pts[-1] - pts[0]) / 1000.0))
    if not spans:
        return
    r.section(f"Full run window ({FULL_RUN_WINDOW_S:g} s, FSW-6) for PAY-6 and PAY-9"
              + (" [--full-run: short runs FAIL]" if full else ""))
    for req, what, ok_what, span in spans:
        r.active = (req,)
        if span >= FULL_RUN_WINDOW_S:
            r.check(True, f"{req} {what} covers the full run window", f"{span:.2f} s recorded")
            continue
        earlier_ok = r.req[req]["failed"] == 0
        msg = (f"{ok_what} {'OK' if earlier_ok else 'checked'} but run is {span:.2f} s, "
               f"full run window ({FULL_RUN_WINDOW_S:g} s) not demonstrated")
        if full:
            r.check(False, f"{req} {what} covers the full run window", msg)
        else:
            r.warn(f"{req} {what}", msg)
            r.not_demonstrated(req, f"run is {span:.1f} s < {FULL_RUN_WINDOW_S:g} s full run window")
    r.active = ()


def check_concurrent(r: Results, folder: Path, cols: dict[str, list[float]], run_info: dict) -> None:
    r.section("Concurrent operation (TP integrated steps 2-4)")
    launch = run_info.get("camera_launch_monotonic_s")
    sensor0 = run_info.get("sensor_start_monotonic_s")
    dur = run_info.get("duration_s")
    if launch is None or dur is None:
        r.info("overlap", "run_info.json missing, run test_both.py to check overlap")
        return
    mono = cols["monotonic_s"]
    r.check(mono[0] <= launch + 1.0 and mono[-1] >= launch + dur - 1.0,
            "sensor log covers the camera recording window",
            f"sensor {mono[0] - launch:+.2f}..{mono[-1] - launch:+.2f} s, "
            f"camera 0..{dur:g} s (relative to camera launch)")
    if sensor0 is not None:
        r.info("sensor logging began after camera launch by", f"{sensor0 - launch:.3f} s")
    r.info("clock note", "streams are aligned on met_s (seconds since camera launch); camera "
                         "frame times in camera_pts.txt alone use the camera's own clock")


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("folder", type=Path, help="results folder from test_both.py (or a sensor_/camera_ folder)")
    p.add_argument("--unloaded", action="store_true", help="check tare offset and noise (sensor unloaded)")
    p.add_argument("--reference", type=float, help="applied reference torque in N*m (load held for the run)")
    p.add_argument("--axis", choices=AXES, default="tz", help="torque axis the load is applied on (default: tz)")
    p.add_argument("--direction", choices=("CW", "CCW"), help="direction label for the table row")
    p.add_argument("--duration", type=float, help="requested duration (if run_info.json is missing)")
    p.add_argument("--duration-tol", type=float, default=1.0, help="allowed clip length error in s (default: 1.0)")
    p.add_argument("--drift-tol-ms", type=float, default=DEFAULT_DRIFT_TOL_MS,
                   help="allowed sensor-clock vs Pi-clock drift over the run in ms (default: %(default)s)")
    p.add_argument("--min-mem-gb", type=float, default=DEFAULT_MIN_MEM_GB,
                   help="minimum payOBC RAM in GB (default: %(default)s, RevE PAY-13)")
    p.add_argument("--full-run", action="store_true",
                   help=f"FAIL PAY-6 / PAY-9 if the run is shorter than the {FULL_RUN_WINDOW_S:g} s "
                        "full run window (default: report NOT DEMONSTRATED)")
    args = p.parse_args()
    return validate(args.folder, args)


def validate(folder: Path, args: argparse.Namespace) -> int:
    """Run every applicable check on a results folder. Returns the exit code."""
    if not folder.is_dir():
        print(f"ERROR: {folder} is not a folder", file=sys.stderr)
        return 2
    csv_path = folder / "torque_sensor.csv"
    has_cam = (folder / "camera.h264").exists() or (folder / "camera_pts.txt").exists()
    if not csv_path.exists() and not has_cam:
        print(f"ERROR: no torque_sensor.csv or camera files in {folder}", file=sys.stderr)
        return 2
    run_info = {}
    if (folder / "run_info.json").exists():
        run_info = json.loads((folder / "run_info.json").read_text())

    r = Results()
    print(f"Validating {folder}")
    streams = run_info.get("streams", {})
    expects_both = (folder.name.startswith("both_") or
                    ("TORQUE" in streams and "CAMERA" in streams))
    expects_camera = expects_both or (folder / "camera.h264").exists() or (folder / "camera_pts.txt").exists()
    expects_torque = expects_both or csv_path.exists()
    csv_format_ok = check_data_format(r, folder, expects_torque, expects_camera)
    cols = None
    if csv_path.exists() and csv_format_ok:
        cols = load_csv(csv_path)
        if cols.get("monotonic_s"):
            check_rate(r, cols)
            if args.unloaded:
                check_unloaded(r, cols)
            if args.reference is not None:
                check_reference(r, cols, args.reference, args.axis, args.direction)
    if has_cam:
        check_camera(r, folder, run_info, args)
    check_full_run(r, cols, folder, args)
    if cols and cols.get("monotonic_s") and has_cam:
        check_streams(r, folder, run_info)
        check_system(r, run_info, args)
        check_drift(r, cols, args)
        check_timebase(r, folder, cols, run_info)
        check_concurrent(r, folder, cols, run_info)
    else:
        r.not_demonstrated("PAY-13", "only checked on test_both.py runs")
    if not getattr(args, "unloaded", False) and (getattr(args, "reference", None) is None or
                                                 abs(args.reference - SMALLEST_LOAD_NM) > OFFSET_TOL_NM):
        r.not_demonstrated("PAY-11", "run with --unloaded (step 3) or --reference 0.0014 (step 4)")
    if getattr(args, "reference", None) is None or abs(args.reference - SMALLEST_LOAD_NM) <= OFFSET_TOL_NM:
        r.not_demonstrated("PAY-12", "run with --reference N (steps 5, 6)")

    r.summary()
    LAST_STATUS.clear()
    LAST_STATUS.update({k: r.status(k) for k in REQUIREMENTS})
    print(f"\n{'ALL CHECKS PASSED' if r.failed == 0 else f'{r.failed} CHECK(S) FAILED'}")
    return 0 if r.failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
