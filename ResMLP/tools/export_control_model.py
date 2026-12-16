#!/usr/bin/env python3
"""Export the 12.11 checkpoint, StandardScaler and matched CH7–CH10 calibration."""

import argparse
import csv
import json
import os
from pathlib import Path
import tempfile

from joblib.numpy_pickle import NumpyUnpickler
import numpy as np
import torch
from export_weights import LightResNet, export_weights


class ScalerUnpickler(NumpyUnpickler):
    """Allow the types used in an uncompressed joblib StandardScaler file."""

    def find_class(self, module, name):
        allowed = {
            ("sklearn.preprocessing._data", "StandardScaler"),
            ("joblib.numpy_pickle", "NumpyArrayWrapper"),
            ("numpy", "ndarray"), ("numpy", "dtype"),
            ("numpy.core.multiarray", "scalar"),
            ("numpy._core.multiarray", "scalar"),
        }
        if (module, name) not in allowed:
            raise ValueError(f"Unexpected scaler type: {module}.{name}")
        return super().find_class(module, name)


def features_for(points_mm):
    points = points_mm / 1000.0
    centers = np.array([[.16, .16, 0], [-.16, .16, 0], [.16, -.16, 0], [-.16, -.16, 0]])
    angles, distances = [], []
    for center in centers:
        dx, dy, dz = (points - center).T
        angles.extend([np.arctan2(dz, np.sqrt(dx**2 + dy**2)), np.arctan2(dy, dx)])
        distances.append(np.sqrt(dx**2 + dy**2 + dz**2))
    angles = np.stack(angles, axis=1)
    return np.hstack([np.sin(angles), np.cos(angles), np.stack(distances, axis=1)])


def records(path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def export(folder, curve_path, output):
    config = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    if config["width"] != 128:
        raise ValueError("Expected the width-128 checkpoint")
    model = LightResNet(width=config["width"]).eval()
    state = torch.load(folder / "ResMLP.pth", map_location="cpu", weights_only=True)
    model.load_state_dict(state)

    scaler_path = folder / "scaler.pkl"
    with scaler_path.open("rb") as source:
        scaler = ScalerUnpickler(str(scaler_path), source, True).load()
    if (scaler.mean_.shape != (20,) or scaler.scale_.shape != (20,)
            or not np.isfinite(scaler.mean_).all() or not np.isfinite(scaler.scale_).all()
            or not (scaler.scale_ > 0).all()):
        raise ValueError("Invalid model scaler")

    curve_rows = records(curve_path)
    if [(r["Channel"], r["VoltageColumn"]) for r in curve_rows] != [
        (f"CH{ch}", f"V{ch-6}") for ch in range(7, 11)
    ]:
        raise ValueError("Expected CH7–CH10 in V1–V4 order")
    curves = np.array([[float(r[key]) for key in ("a", "b", "c")] for r in curve_rows])

    vectors = records(folder / "test_sincos_predictions.csv")
    points = np.array([[float(r[k]) for k in ("X", "Y", "Z")] for r in vectors])
    phases = records(folder / "phase_predictions.csv")
    if (len(points) != 87 or not np.all(points[:, 2] == 3145)
            or any(float(r["Z"]) != 3145 for r in phases)):
        raise ValueError("Expected the 12.11 evaluation plane at 3145 mm")
    expected = np.array([[float(r[f"pred_{trig}_phi{i}"])
                          for trig in ("sin", "cos") for i in range(1, 5)] for r in vectors])
    torch.set_num_threads(1)
    with torch.inference_mode():
        actual = model(torch.tensor(scaler.transform(features_for(points)), dtype=torch.float32)).numpy()
    np.testing.assert_allclose(actual, expected, atol=1e-5, rtol=1e-5)
    print(f"Verified {len(points)} archived sin/cos vectors, max error {abs(actual-expected).max():.8g}")

    weights = {k: v for k, v in state.items() if v.is_floating_point()}
    weights.update({
        "input.mean": torch.tensor(scaler.mean_, dtype=torch.float32),
        "input.scale": torch.tensor(scaler.scale_, dtype=torch.float32),
        "voltage.coefficients": torch.tensor(curves, dtype=torch.float32),
        "voltage.settings": torch.tensor([points[0, 2], 0.2, 14], dtype=torch.float32),
    })
    if not all(torch.isfinite(v).all() for v in weights.values()):
        raise ValueError("Nonfinite weight or calibration value")

    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as folder_name:
        temporary = Path(folder_name) / output.name
        export_weights(weights, temporary)
        os.replace(temporary, output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint_folder", type=Path)
    parser.add_argument("calibration_coefficients_csv", type=Path)
    parser.add_argument("output_weights", type=Path)
    args = parser.parse_args()
    export(args.checkpoint_folder, args.calibration_coefficients_csv, args.output_weights)
