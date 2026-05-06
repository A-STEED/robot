#!/usr/bin/env python3
"""
Train a tiny normal-behavior autoencoder and export a TFLite model.

This script uses only rows with label=0 as normal data.
The model input must be normalized with the generated mean/std values.
The model output reconstructs the normalized input.
On STM32, compute MSE(input_norm, output_norm). If MSE > threshold, it is abnormal.
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np
import tensorflow as tf


FEATURES = [
    "x",
    "y",
    "h",
    "yaw_err",
    "left_speed",
    "right_speed",
    "remaining",
    "goal",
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
    inputs = tf.keras.Input(shape=(len(FEATURES),), name="robot_features")
    x = tf.keras.layers.Dense(16, activation="relu")(inputs)
    x = tf.keras.layers.Dense(4, activation="relu")(x)
    x = tf.keras.layers.Dense(16, activation="relu")(x)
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

#define ROBOT_AI_FEATURE_COUNT 8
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
    parser.add_argument("csv_file", type=Path)
    parser.add_argument("-o", "--out-dir", type=Path, default=Path("Tools/AI/model_out"))
    parser.add_argument("--epochs", type=int, default=120)
    parser.add_argument("--threshold-percentile", type=float, default=99.5)
    args = parser.parse_args()

    x_all, labels = load_csv(args.csv_file)
    x_normal = x_all[labels == 0]
    if len(x_normal) < 50:
        raise SystemExit("Need at least 50 normal rows. More is better.")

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

    pred = model.predict(x_train, verbose=0)
    mse = np.mean(np.square(pred - x_train), axis=1)
    threshold = float(np.percentile(mse, args.threshold_percentile))

    args.out_dir.mkdir(parents=True, exist_ok=True)
    keras_path = args.out_dir / "robot_fault_autoencoder.keras"
    tflite_path = args.out_dir / "robot_fault_autoencoder.tflite"
    params_path = args.out_dir / "robot_ai_params.h"

    model.save(keras_path)

    converter = tf.lite.TFLiteConverter.from_keras_model(model)
    converter.optimizations = [tf.lite.Optimize.DEFAULT]
    tflite_model = converter.convert()
    tflite_path.write_bytes(tflite_model)

    write_params_header(params_path, mean, std, threshold)

    print(f"Saved Keras model: {keras_path}")
    print(f"Saved TFLite model: {tflite_path}")
    print(f"Saved STM32 params: {params_path}")
    print(f"Normal rows: {len(x_normal)}")
    print(f"Training MSE threshold: {threshold:.9g}")


if __name__ == "__main__":
    main()
