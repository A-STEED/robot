#!/usr/bin/env python3
"""
Convert STM32 IMU serial logs into a clean CSV.

Normal files should use label 0. Fault files should use label 1.
The parser accepts both IMU_DATA and IMU_FAULT lines:

  IMU_DATA ax=... ay=... az=... gx=... gy=... gz=... roll=... pitch=... yaw=...
  IMU_FAULT ax=... ay=... az=... gx=... gy=... gz=... roll=... pitch=... yaw=...
"""

from __future__ import annotations

import argparse
import csv
import re
from pathlib import Path


IMU_RE = re.compile(
    r"(?P<type>IMU_DATA|IMU_FAULT)\s+"
    r"ax=(?P<ax>-?\d+(?:\.\d+)?)\s+"
    r"ay=(?P<ay>-?\d+(?:\.\d+)?)\s+"
    r"az=(?P<az>-?\d+(?:\.\d+)?)\s+"
    r"gx=(?P<gx>-?\d+(?:\.\d+)?)\s+"
    r"gy=(?P<gy>-?\d+(?:\.\d+)?)\s+"
    r"gz=(?P<gz>-?\d+(?:\.\d+)?)\s+"
    r"roll=(?P<roll>-?\d+(?:\.\d+)?)\s+"
    r"pitch=(?P<pitch>-?\d+(?:\.\d+)?)\s+"
    r"yaw=(?P<yaw>-?\d+(?:\.\d+)?)"
)

FIELDS = [
    "source",
    "event",
    "ax",
    "ay",
    "az",
    "gx",
    "gy",
    "gz",
    "roll",
    "pitch",
    "yaw",
    "label",
]


def expand_paths(items: list[Path]) -> list[Path]:
    paths: list[Path] = []
    for item in items:
        matches = sorted(item.parent.glob(item.name))
        if matches:
            paths.extend(matches)
        else:
            paths.append(item)
    return paths


def parse_paths(paths: list[Path], label: int) -> list[dict[str, str]]:
    rows: list[dict[str, str]] = []
    for path in paths:
        with path.open("r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                match = IMU_RE.search(line)
                if not match:
                    continue

                row = {field: match.group(field) for field in FIELDS if field in match.groupdict()}
                row["source"] = path.name
                row["event"] = match.group("type")
                row["label"] = str(label)
                rows.append(row)
    return rows


def write_csv(rows: list[dict[str, str]], output: Path) -> None:
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--normal", nargs="+", type=Path, required=True)
    parser.add_argument("--fault", nargs="+", type=Path, default=[])
    parser.add_argument("-o", "--output", type=Path, default=Path("Tools/AI/data/imu_dataset.csv"))
    args = parser.parse_args()

    normal_paths = expand_paths(args.normal)
    fault_paths = expand_paths(args.fault)

    rows = parse_paths(normal_paths, 0)
    rows.extend(parse_paths(fault_paths, 1))

    if not rows:
        raise SystemExit("No IMU rows found. Check log files.")

    write_csv(rows, args.output)
    print(f"Wrote {len(rows)} rows to {args.output}")
    print(f"Normal files: {len(normal_paths)}")
    print(f"Fault files: {len(fault_paths)}")


if __name__ == "__main__":
    main()
