import argparse
from pathlib import Path

import onnx
from rknn.api import RKNN


def check_model(path):
    model = onnx.load(str(path))
    onnx.checker.check_model(model)
    inputs = [[dim.dim_value for dim in item.type.tensor_type.shape.dim]
              for item in model.graph.input]
    outputs = [[dim.dim_value for dim in item.type.tensor_type.shape.dim]
               for item in model.graph.output]
    expected = [[1, channels, grid, grid]
                for grid in (80, 40, 20) for channels in (64, 1, 1)]
    if inputs != [[1, 3, 640, 640]] or outputs != expected:
        raise ValueError(f"Expected optimized antenna YOLOv8 (9 outputs), got {inputs}, {outputs}")


def checked(result, action):
    if result != 0:
        raise RuntimeError(f"{action} failed: {result}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("onnx", type=Path)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--target", choices=("rk3568", "rk3588"), default="rk3588")
    args = parser.parse_args()
    model_path = args.onnx.resolve(strict=True)
    dataset_path = args.dataset.resolve(strict=True)
    output_path = args.output.resolve()
    if output_path.exists():
        raise FileExistsError(f"Refusing to overwrite {output_path}")
    check_model(model_path)

    images = [line.strip() for line in dataset_path.read_text(encoding="utf-8-sig").splitlines()
              if line.strip()]
    if not images:
        raise ValueError("Empty calibration dataset")
    for image in images:
        if not (dataset_path.parent / image).is_file():
            raise FileNotFoundError(dataset_path.parent / image)

    normalized_list = output_path.with_suffix(".calibration.txt")
    normalized_list.write_text(
        "\n".join(str((dataset_path.parent / image).resolve()) for image in images) + "\n",
        encoding="utf-8")
    rknn = RKNN(verbose=False)
    try:
        checked(rknn.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]],
                            target_platform=args.target), "config")
        checked(rknn.load_onnx(model=str(model_path)), "load")
        checked(rknn.build(do_quantization=True, dataset=str(normalized_list)), "build")
        checked(rknn.export_rknn(str(output_path)), "export")
    finally:
        rknn.release()
    print(f"PASS: {args.target} INT8 with {len(images)} calibration images: {output_path}")


if __name__ == "__main__":
    main()
