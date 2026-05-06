#!/usr/bin/env python3
"""
Convert STM32 robot serial logs into a training CSV.

Supported log formats:

1) Preferred AI_DATA line:
   AI_DATA x=123.4 y=56.7 h=89.2 yaw_err=3.1 L=18 R=16 remain=1200 goal=1300 label=0

2) Existing project logs:
   NAV X=123.4mm Y=56.7mm H=89.2deg L=... R=...
   Route TRACK seg=1/7 goal=1300mm remain=1200mm H=89.2 yaw_err=3.1 ... L=18 R=16 ...

3) Navigation + motor command logs:
   NAV X=123.4mm Y=56.7mm H=89.2deg L=...
   Motor task received command: 2, speed_l=18, speed_r=16, target_yaw=90.00, use_pid=0

The output CSV columns are:
   x,y,h,yaw_err,left_speed,right_speed,remaining,goal,label
"""

from __future__ import annotations

import argparse
import csv
import re
from pathlib import Path


AI_DATA_RE = re.compile(
    r"AI_DATA\s+"
    r"x=(?P<x>-?\d+(?:\.\d+)?)\s+"
    r"y=(?P<y>-?\d+(?:\.\d+)?)\s+"
    r"h=(?P<h>-?\d+(?:\.\d+)?)\s+"
    r"yaw_err=(?P<yaw_err>-?\d+(?:\.\d+)?)\s+"
    r"L=(?P<left_speed>-?\d+)\s+"
    r"R=(?P<right_speed>-?\d+)\s+"
    r"remain=(?P<remaining>-?\d+(?:\.\d+)?)\s+"
    r"goal=(?P<goal>-?\d+(?:\.\d+)?)"
    r"(?:\s+label=(?P<label>\d+))?"
)

NAV_RE = re.compile(
    r"(?:NAV|POSE)\s+"
    r"X=(?P<x>-?\d+(?:\.\d+)?)mm\s+"
    r"Y=(?P<y>-?\d+(?:\.\d+)?)mm\s+"
    r"H=(?P<h>-?\d+(?:\.\d+)?)(?:deg)?"
)

ROUTE_RE = re.compile(
    r"Route\s+\w+\s+.*?"
    r"goal=(?P<goal>-?\d+(?:\.\d+)?)mm\s+"
    r"remain=(?P<remaining>-?\d+(?:\.\d+)?)mm\s+"
    r"H=(?P<h>-?\d+(?:\.\d+)?)\s+"
    r"yaw_err=(?P<yaw_err>-?\d+(?:\.\d+)?).*?"
    r"L=(?P<left_speed>-?\d+)\s+"
    r"R=(?P<right_speed>-?\d+)"
)

MOTOR_CMD_RE = re.compile(
    r"Motor task received command:\s*"
    r"(?P<command>\d+),\s*"
    r"speed_l=(?P<left_speed>-?\d+),\s*"
    r"speed_r=(?P<right_speed>-?\d+),\s*"
    r"target_yaw=(?P<target_yaw>-?\d+(?:\.\d+)?)"
)

FIELDS = [
    "x",
    "y",
    "h",
    "yaw_err",
    "left_speed",
    "right_speed",
    "remaining",
    "goal",
    "label",
]


def parse_number_dict(match: re.Match[str]) -> dict[str, float]:
    values: dict[str, float] = {}
    for key, value in match.groupdict().items():
        if value is not None:
            values[key] = float(value)
    return values


def wrap_deg(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


def parse_files(paths: list[Path], default_label: int) -> list[dict[str, float]]:
    rows: list[dict[str, float]] = []
    latest_pose: dict[str, float] | None = None

    for path in paths:
        with path.open("r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                ai_match = AI_DATA_RE.search(line)
                if ai_match:
                    row = parse_number_dict(ai_match)
                    row["label"] = float(row.get("label", default_label))
                    rows.append(row)
                    continue

                nav_match = NAV_RE.search(line)
                if nav_match:
                    latest_pose = parse_number_dict(nav_match)
                    continue

                route_match = ROUTE_RE.search(line)
                if route_match and latest_pose is not None:
                    row = parse_number_dict(route_match)
                    row["x"] = latest_pose["x"]
                    row["y"] = latest_pose["y"]
                    row["h"] = row.get("h", latest_pose["h"])
                    row["label"] = float(default_label)
                    rows.append(row)
                    continue

                motor_match = MOTOR_CMD_RE.search(line)
                if motor_match and latest_pose is not None:
                    motor = parse_number_dict(motor_match)
                    if int(motor["command"]) != 2:
                        continue

                    # This log format does not contain route remaining/goal fields.
                    # Keep them at 0 for the first normal-motion anomaly model.
                    rows.append(
                        {
                            "x": latest_pose["x"],
                            "y": latest_pose["y"],
                            "h": latest_pose["h"],
                            "yaw_err": wrap_deg(motor["target_yaw"] - latest_pose["h"]),
                            "left_speed": motor["left_speed"],
                            "right_speed": motor["right_speed"],
                            "remaining": 0.0,
                            "goal": 0.0,
                            "label": float(default_label),
                        }
                    )

    return rows


def write_csv(rows: list[dict[str, float]], output: Path) -> None:
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow(
                {
                    field: int(row[field])
                    if field == "label"
                    else f"{float(row[field]):.6f}"
                    for field in FIELDS
                }
            )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("logs", nargs="+", type=Path, help="Raw serial log files or glob patterns.")
    parser.add_argument("-o", "--output", type=Path, default=Path("Tools/AI/data/robot_log.csv"))
    parser.add_argument("--label", type=int, default=0, help="Default label for lines without label.")
    args = parser.parse_args()

    log_paths: list[Path] = []
    for item in args.logs:
        matches = sorted(item.parent.glob(item.name))
        if matches:
            log_paths.extend(matches)
        else:
            log_paths.append(item)

    rows = parse_files(log_paths, args.label)
    if not rows:
        raise SystemExit("No usable data rows found. Check log format.")

    write_csv(rows, args.output)
    print(f"Wrote {len(rows)} rows to {args.output}")


if __name__ == "__main__":
    main()
