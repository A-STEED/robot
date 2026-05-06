#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np
import tensorflow as tf


FEATURES = [
    "ax",
    "ay",
    "az",
    "gx",
    "gy",
    "gz",
    "roll",
    "pitch",
    "yaw",
]


def load_csv(path: Path) -> tuple[np.ndarray, np.ndarray]:
    xs: list[list[float]] = []
    labels: list[int] = []
    with path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            xs.append([float(row[name]) for name in FEATURES])
            labels.append(int(float(row.get("label", 0))))
    return np.asarray(xs, dtype=np.float32), np.asarray(labels, dtype=np.int32)


def write_params_header(path: Path, mean: np.ndarray, std: np.ndarray, threshold: float) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)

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
    path.write_text(text, encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("keras_model", type=Path)
    parser.add_argument("csv_file", type=Path)
    parser.add_argument("-o", "--out-dir", type=Path, default=Path("Tools/AI/model_out_imu"))
    args = parser.parse_args()

    x_all, labels = load_csv(args.csv_file)
    x_normal = x_all[labels == 0]
    x_fault = x_all[labels != 0]
    if len(x_normal) < 50:
        raise SystemExit("Need at least 50 normal rows.")

    mean = x_normal.mean(axis=0)
    std = x_normal.std(axis=0)
    std[std < 1.0e-6] = 1.0
    x_norm = (x_normal - mean) / std

    model = tf.keras.models.load_model(args.keras_model)
    pred_normal = model.predict(x_norm, verbose=0)
    normal_mse = np.mean(np.square(pred_normal - x_norm), axis=1)
    threshold = float(np.percentile(normal_mse, 99.5))

    if len(x_fault) > 0:
        x_fault_norm = (x_fault - mean) / std
        pred_fault = model.predict(x_fault_norm, verbose=0)
        fault_mse = np.mean(np.square(pred_fault - x_fault_norm), axis=1)
        detected = int(np.sum(fault_mse > threshold))
        print(f"Fault rows above threshold: {detected}/{len(fault_mse)}")

    args.out_dir.mkdir(parents=True, exist_ok=True)
    tflite_path = args.out_dir / "robot_imu_autoencoder.tflite"
    params_path = args.out_dir / "robot_ai_params.h"

    converter = tf.lite.TFLiteConverter.from_keras_model(model)
    converter.optimizations = [tf.lite.Optimize.DEFAULT]
    tflite_model = converter.convert()
    tflite_path.write_bytes(tflite_model)
    write_params_header(params_path, mean, std, threshold)

    print(f"Saved TFLite model: {tflite_path}")
    print(f"Saved STM32 params: {params_path}")
    print(f"Threshold: {threshold:.9g}")


if __name__ == "__main__":
    main()
