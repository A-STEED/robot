#!/usr/bin/env python3
"""
Train a tiny IMU normal-behavior autoencoder and export a TFLite model.

Input features:
  ax, ay, az, gx, gy, gz, roll, pitch, yaw

Only label=0 rows are used for training. Rows with label=1 are used only for
evaluation, so bad samples do not teach the model that faults are normal.
"""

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


def build_model() -> tf.keras.Model:
    inputs = tf.keras.Input(shape=(len(FEATURES),), name="robot_imu_features")
    x = tf.keras.layers.Dense(18, activation="relu")(inputs)
    x = tf.keras.layers.Dense(5, activation="relu")(x)
    x = tf.keras.layers.Dense(18, activation="relu")(x)
    outputs = tf.keras.layers.Dense(len(FEATURES), name="reconstruction")(x)
    model = tf.keras.Model(inputs, outputs)
    model.compile(optimizer=tf.keras.optimizers.Adam(learning_rate=0.001), loss="mse")
    return model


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


def describe_scores(name: str, scores: np.ndarray) -> str:
    if len(scores) == 0:
        return f"{name}: no rows"
    return (
        f"{name}: count={len(scores)} "
        f"min={float(np.min(scores)):.6g} "
        f"p50={float(np.percentile(scores, 50)):.6g} "
        f"p95={float(np.percentile(scores, 95)):.6g} "
        f"max={float(np.max(scores)):.6g}"
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_file", type=Path)
    parser.add_argument("-o", "--out-dir", type=Path, default=Path("Tools/AI/model_out_imu"))
    parser.add_argument("--epochs", type=int, default=180)
    parser.add_argument("--threshold-percentile", type=float, default=99.5)
    parser.add_argument("--skip-tflite", action="store_true", help="Only train and save Keras/params, do not export TFLite.")
    args = parser.parse_args()

    x_all, labels = load_csv(args.csv_file)
    x_normal = x_all[labels == 0]
    x_fault = x_all[labels != 0]
    if len(x_normal) < 50:
        raise SystemExit("Need at least 50 normal IMU rows. More is better.")

    mean = x_normal.mean(axis=0)
    std = x_normal.std(axis=0)
    std[std < 1.0e-6] = 1.0
    x_train = (x_normal - mean) / std

    model = build_model()
    model.fit(
        x_train,
        x_train,
        epochs=args.epochs,
        batch_size=32,
        validation_split=0.15,
        shuffle=True,
        verbose=2,
    )

    pred_normal = model.predict(x_train, verbose=0)
    normal_mse = np.mean(np.square(pred_normal - x_train), axis=1)
    threshold = float(np.percentile(normal_mse, args.threshold_percentile))

    fault_mse = np.asarray([], dtype=np.float32)
    if len(x_fault) > 0:
        x_fault_norm = (x_fault - mean) / std
        pred_fault = model.predict(x_fault_norm, verbose=0)
        fault_mse = np.mean(np.square(pred_fault - x_fault_norm), axis=1)

    args.out_dir.mkdir(parents=True, exist_ok=True)
    keras_path = args.out_dir / "robot_imu_autoencoder.keras"
    tflite_path = args.out_dir / "robot_imu_autoencoder.tflite"
    params_path = args.out_dir / "robot_ai_params.h"

    model.save(keras_path)
    write_params_header(params_path, mean, std, threshold)

    print(f"Saved Keras model: {keras_path}")
    print(f"Saved STM32 params: {params_path}")
    print(f"Normal rows: {len(x_normal)}")
    print(f"Fault rows used for evaluation only: {len(x_fault)}")
    print(f"Training MSE threshold: {threshold:.9g}")
    print(describe_scores("Normal MSE", normal_mse))
    print(describe_scores("Fault MSE", fault_mse))
    if len(fault_mse) > 0:
        detected = int(np.sum(fault_mse > threshold))
        print(f"Fault rows above threshold: {detected}/{len(fault_mse)}")

    if not args.skip_tflite:
        converter = tf.lite.TFLiteConverter.from_keras_model(model)
        converter.optimizations = [tf.lite.Optimize.DEFAULT]
        tflite_model = converter.convert()
        tflite_path.write_bytes(tflite_model)
        print(f"Saved TFLite model: {tflite_path}")


if __name__ == "__main__":
    main()
