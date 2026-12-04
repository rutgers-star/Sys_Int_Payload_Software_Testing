#!/usr/bin/env python3
"""Verify the stream-file SHA-256 hashes in a results folder.

TP payload computer step 6 (retrieved data matches what was stored). Run it on
the copy after retrieving the folder from the Pi (step 5).

Usage: python3 verify_run.py results/both_<UTC>
"""

from __future__ import annotations

import argparse
import hashlib
import re
import sys
from pathlib import Path

STREAMS = {
    "TORQUE": ("torque_sensor.csv",),
    "CAMERA": ("camera.h264", "camera_pts.txt", "camera_frames.csv"),
}
ALL_FILES = {name for files in STREAMS.values() for name in files}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def verify(folder: Path) -> int:
    """Print per-file and per-stream results. Return 1 if anything mismatches."""
    manifest = folder / "checksums.sha256"
    expected: dict[str, str] = {}
    manifest_ok = manifest.is_file()
    if manifest_ok:
        try:
            for line in manifest.read_text(encoding="ascii").splitlines():
                parts = line.split(maxsplit=1)
                if len(parts) != 2:
                    manifest_ok = False
                    continue
                digest, name = parts
                name = name.lstrip("*")
                if name not in ALL_FILES or not re.fullmatch(r"[0-9a-fA-F]{64}", digest):
                    manifest_ok = False
                    continue
                if name in expected:
                    manifest_ok = False
                expected[name] = digest.lower()
        except (OSError, UnicodeError):
            manifest_ok = False

    failed = not manifest_ok or set(expected) != ALL_FILES
    if not manifest_ok:
        print("[FAIL] checksums.sha256 is missing or malformed")
    elif set(expected) != ALL_FILES:
        missing = sorted(ALL_FILES - set(expected))
        print(f"[FAIL] checksums.sha256 is missing entries: {', '.join(missing)}")

    results: dict[str, bool] = {}
    for name in sorted(ALL_FILES):
        path = folder / name
        if not path.is_file():
            ok = False
            detail = "file missing"
        elif name not in expected:
            ok = False
            detail = "no valid checksum entry"
        else:
            try:
                actual = sha256(path)
                ok = actual == expected[name]
                detail = "SHA-256 matches" if ok else f"expected {expected[name]}, got {actual}"
            except OSError as exc:
                ok = False
                detail = f"could not read file: {exc}"
        results[name] = ok
        failed |= not ok
        print(f"  [{'PASS' if ok else 'FAIL'}] {name} - {detail}")

    for stream, files in STREAMS.items():
        ok = manifest_ok and set(expected) == ALL_FILES and all(results[name] for name in files)
        failed |= not ok
        print(f"[{'PASS' if ok else 'FAIL'}] {stream} stream")
    print(f"{'ALL CHECKSUMS PASS' if not failed else 'CHECKSUM VERIFICATION FAILED'}")
    return 1 if failed else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="results folder to verify")
    args = parser.parse_args()
    if not args.folder.is_dir():
        print(f"ERROR: {args.folder} is not a folder", file=sys.stderr)
        return 2
    return verify(args.folder)


if __name__ == "__main__":
    sys.exit(main())
