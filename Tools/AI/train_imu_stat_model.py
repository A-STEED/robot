#!/usr/bin/env python3
"""
Train a tiny IMU anomaly model from normal rows.

This exports mean/std/threshold for a normalized reconstruction-distance style
score:

  score = mean(((x - mean) / std)^2)

If score is above the threshold, the row is abnormal.
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np


FEATURES = ["ax", "ay", "az", "gx", "gy", "gz", "roll", "pitch", "yaw"]


def load_csv(path: Path) -> tuple[np.ndarray, np.ndarray]:
    xs: list[list[float]] = []
    labels: list[int] = []
    with path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            xs.append([float(row[name]) for name in FEATURES])
            labels.append(int(float(row.get("label", 0))))
    return np.asarray(xs, dtype=np.float32), np.asarray(labels, dtype=np.int32)


def write_header(path: Path, mean: np.ndarray, std: np.ndarray, threshold: float) -> None:
    def c_array(values: np.ndarray) -> str:
        return ", ".join(f"{float(v):.9g}f" for v in values)

    text = f"""#ifndef ROBOT_AI_PARAMS_H
#define ROBOT_AI_PARAMS_H

#define ROBOT_AI_FEATURE_COUNT {len(FEATURES)}
#define ROBOT_AI_RECON_ERROR_THRESHOLD {threshold:.9g}f

static const float ROBOT_AI_FEATURE_MEAN[ROBOT_AI_FEATURE_COUNT] = {{
    {c_array(mean)}
}};

static const float ROBOT_AI_FEATURE_STD[ROBOT_AI_FEATURE_COUNT] = {{
    {c_array(std)}
}};

#endif
"""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def score_rows(x: np.ndarray, mean: np.ndarray, std: np.ndarray) -> np.ndarray:
    z = (x - mean) / std
    return np.mean(np.square(z), axis=1)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_file", type=Path)
    parser.add_argument("-o", "--out-dir", type=Path, default=Path("Tools/AI/model_out_imu_stat"))
    parser.add_argument("--threshold-percentile", type=float, default=99.5)
    parser.add_argument("--threshold-margin", type=float, default=1.0)
    args = parser.parse_args()

    x_all, labels = load_csv(args.csv_file)
    x_normal = x_all[labels == 0]
    x_fault = x_all[labels != 0]
    if len(x_normal) < 50:
        raise SystemExit("Need at least 50 normal rows.")

    mean = x_normal.mean(axis=0)
    std = x_normal.std(axis=0)
    std[std < 1.0e-6] = 1.0

    normal_scores = score_rows(x_normal, mean, std)
    fault_scores = score_rows(x_fault, mean, std) if len(x_fault) else np.asarray([], dtype=np.float32)
    threshold = float(np.percentile(normal_scores, args.threshold_percentile) * args.threshold_margin)

    out_header = args.out_dir / "robot_ai_params.h"
    write_header(out_header, mean, std, threshold)

    print(f"Saved STM32 params: {out_header}")
    print(f"Normal rows: {len(x_normal)}")
    print(f"Fault rows used for evaluation only: {len(x_fault)}")
    print(f"Threshold: {threshold:.9g}")
    print(f"Normal score max: {float(normal_scores.max()):.9g}")
    if len(fault_scores):
        detected = int(np.sum(fault_scores > threshold))
        print(f"Fault score min: {float(fault_scores.min()):.9g}")
        print(f"Fault score max: {float(fault_scores.max()):.9g}")
        print(f"Fault rows above threshold: {detected}/{len(fault_scores)}")


if __name__ == "__main__":
    main()
