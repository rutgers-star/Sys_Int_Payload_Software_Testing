#!/usr/bin/env python3
"""Correlate the largest torque-sensor step/spike with its nearest camera frame.

TP torque step 8: timestamp correlation between the torque and camera streams
(the RVM cites CDH-2 / CDH-8; the pressure sensor is no longer used). Both
times come from met_s, which is on the Pi monotonic clock.

Usage: python3 tap_event.py results/both_<UTC> [--threshold-ms 100]
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from pathlib import Path

AXES = ("fx", "fy", "fz", "tx", "ty", "tz")


def find_event(folder: Path, baseline_window_s: float = 1.0) -> dict:
    """Find the largest absolute deviation from a trailing, per-axis median."""
    path = folder / "torque_sensor.csv"
    best: dict | None = None
    last_met = None
    history: dict[str, list[tuple[float, float]]] = {axis: [] for axis in AXES}
    with path.open(newline="", encoding="utf-8") as source:
        for row_number, row in enumerate(csv.DictReader(source), 2):
            try:
                met = float(row["met_s"])
                values = {axis: float(row[axis]) for axis in AXES}
                utc = row["utc_time"]
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"invalid torque CSV row {row_number}: {exc}") from exc
            if not math.isfinite(met) or any(not math.isfinite(v) for v in values.values()):
                raise ValueError(f"non-finite timestamp or measurement in torque CSV row {row_number}")
            if last_met is not None and met <= last_met:
                raise ValueError(f"met_s is not strictly increasing at torque CSV row {row_number}")
            last_met = met
            for axis, value in values.items():
                prior = history[axis]
                cutoff = met - baseline_window_s
                while prior and prior[0][0] < cutoff:
                    prior.pop(0)
                if len(prior) >= 3:
                    baseline = statistics.median(v for _, v in prior)
                    deviation = value - baseline
                    magnitude = abs(deviation)
                    if best is None or magnitude > best["magnitude"]:
                        best = {"met_s": met, "utc_time": utc, "axis": axis,
                                "value": value, "baseline": baseline,
                                "deviation": deviation, "magnitude": magnitude}
                prior.append((met, value))
    if best is None:
        raise ValueError("not enough torque rows to form a rolling baseline")
    return best


def nearest_frame(folder: Path, met_s: float) -> tuple[dict, float]:
    """Return the camera frame nearest to met_s and its signed delta in seconds."""
    path = folder / "camera_frames.csv"
    nearest = None
    with path.open(newline="", encoding="utf-8") as source:
        for row_number, row in enumerate(csv.DictReader(source), 2):
            try:
                frame_met = float(row["met_s"])
                frame = {"index": row.get("frame_index", "?"),
                         "utc_time": row.get("utc_time", ""), "met_s": frame_met}
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"invalid camera_frames.csv row {row_number}: {exc}") from exc
            if not math.isfinite(frame_met):
                raise ValueError(f"non-finite met_s in camera_frames.csv row {row_number}")
            delta = frame_met - met_s
            if nearest is None or abs(delta) < abs(nearest[1]):
                nearest = (frame, delta)
    if nearest is None:
        raise ValueError("camera_frames.csv has no frames")
    return nearest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="results folder from test_both.py")
    parser.add_argument("--threshold-ms", type=float, default=100.0,
                        help="maximum event-to-frame difference to pass (default: %(default)s ms)")
    parser.add_argument("--baseline-window-s", type=float, default=1.0,
                        help="trailing window for each axis median (default: %(default)s s)")
    args = parser.parse_args()
    if not args.folder.is_dir():
        print(f"ERROR: {args.folder} is not a folder", file=sys.stderr)
        return 2
    if args.threshold_ms < 0 or args.baseline_window_s <= 0:
        parser.error("threshold must be non-negative and baseline window must be positive")
    try:
        event = find_event(args.folder, args.baseline_window_s)
        frame, delta_s = nearest_frame(args.folder, event["met_s"])
    except (OSError, UnicodeError, csv.Error, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    delta_ms = delta_s * 1000
    print(f"Largest torque event: {event['axis']}={event['value']:.9g} "
          f"(baseline {event['baseline']:.9g}, step {event['deviation']:+.9g})")
    print(f"  Sensor event: met_s={event['met_s']:.6f}, UTC={event['utc_time']}")
    print(f"  Nearest camera frame: #{frame['index']} met_s={frame['met_s']:.6f}, "
          f"UTC={frame['utc_time']}")
    print(f"  Frame minus event: {delta_ms:+.3f} ms (absolute {abs(delta_ms):.3f} ms)")
    print("  Camera alignment uncertainty: frame times are placed from first data in the file, "
          "good to about tens of ms.")
    passed = abs(delta_ms) <= args.threshold_ms
    print(f"{'PASS' if passed else 'FAIL'}: event/frame difference <= {args.threshold_ms:g} ms")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
