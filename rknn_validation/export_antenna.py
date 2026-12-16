"""Export a one-class Ultralytics YOLOv8 detect checkpoint for the C++ DFL decoder."""
import argparse
from pathlib import Path
from types import MethodType

import onnx
import torch
from ultralytics import YOLO
from ultralytics.nn.modules import C2f, Detect


def rockchip_outputs(head, features):
    outputs = []
    for i, feature in enumerate(features):
        box = head.cv2[i](feature)
        score = head.cv3[i](feature).sigmoid()
        score_sum = score.sum(dim=1, keepdim=True).clamp(0, 1)
        outputs.extend((box, score, score_sum))
    return tuple(outputs)


@torch.no_grad()
def export(checkpoint, output):
    if output.exists():
        raise FileExistsError(output)
    # Only load trusted local training checkpoints.
    net = YOLO(checkpoint).model.cpu().float().eval().fuse()
    head = net.model[-1]
    if (type(head) is not Detect or head.nc != 1 or head.reg_max != 16
            or head.stride.tolist() != [8, 16, 32] or net.names[0] != 'antenna'):
        raise ValueError('Expected one antenna class, 16 DFL bins and strides 8/16/32')
    x = torch.rand(1, 3, 640, 640, generator=torch.Generator().manual_seed(42))
    _, original = net(x)
    for module in net.modules():
        if isinstance(module, C2f):
            module.forward = module.forward_split
    head.forward = MethodType(rockchip_outputs, head)
    result = net(x)
    for i, feature in enumerate(original):
        box, score, total = result[i*3:i*3+3]
        torch.testing.assert_close(box, feature[:, :64])
        torch.testing.assert_close(score, feature[:, 64:].sigmoid())
        torch.testing.assert_close(total, score)
    names = [f'{key}_{g}' for g in (80, 40, 20) for key in ('dfl', 'score', 'sum')]
    torch.onnx.export(net, x, str(output), opset_version=12, input_names=['images'],
                      output_names=names, do_constant_folding=True)
    graph = onnx.load(str(output))
    onnx.checker.check_model(graph)
    shapes = [[dim.dim_value for dim in v.type.tensor_type.shape.dim] for v in graph.graph.output]
    if shapes != [[1, c, g, g] for g in (80, 40, 20) for c in (64, 1, 1)]:
        raise ValueError(shapes)
    print('PASS: reference head and nine ONNX output shapes', shapes)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('checkpoint', type=Path)
    ap.add_argument('output', type=Path)
    args = ap.parse_args()
    export(args.checkpoint, args.output)
