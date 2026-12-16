# RKNN 双平台静态推理验证

## 模型与转换

原 RK3568 模型保留在 `Antenna_Visioner/model/yolov8/best.rknn`。
RK3588 模型为同目录的 `best_rk3588.rknn`。

### 2026-12-14 当前 RK3588 模型

使用 7∶2∶1 混合训练的 YOLOv8n 第 48 轮权重。Windows 端使用 Ultralytics 8.3.243、
PyTorch 2.5.1 和 ONNX 1.18.0，Linux 端使用 RKNN-Toolkit2 2.3.2。
导出时保留三个尺度各自的 DFL、sigmoid 分数及分数和，匹配部署端的九输出解码。

```bash
python export_antenna.py /path/to/best.pt mix721.onnx
python convert_antenna.py mix721.onnx /path/to/Antenna_mix59.txt best_rk3588.rknn --target rk3588
```

仅使用训练集来源的校准图。原 49 张中有 7 张与测试集同帧、3 张与验证集同帧，
排除后保留 39 张。按目标位置、全图和框内亮度补入 20 张 rx 训练图。
统一为 640×640 PNG，非正方形原图等比例缩放后以灰度 114 补边。
工具提示首层卷积权重有离群值。已用独立留出的 300 张图片做板端复核。

| 文件 | SHA-256 |
|---|---|
| best.pt | `706001154053f32867f301268835f11d31abcbf389ee734e71b607f2f4bf913b` |
| mix721.onnx | `eb47767d21dbc8b40085f64b5754de0640be2adae8368216281b517d377f384e` |
| best_rk3588.rknn | `a844dfcc9af78d1eba801592620af2bce6307c9d0026eae5c4297467f724cc95` |

RK3588 实测 Runtime 2.3.0、驱动 0.9.8。对每张 640×640 图片，
普通 API、三次零拷贝和本次实验补充的共享 DMA 路径在规定容差内一致。
板端固定置信度 0.25、NMS 0.45，300 张均仅检出一个正确框且 IoU ≥ 0.5。
中心相对标注的平均欧氏误差从电脑浮点 0.720 px 变为板端 0.983 px，
其中包含板端整数框的影响。正式 Qt 目录静态测试通过。未覆盖真实相机实时输入。

### 2026-12-01 历史模型

原始普通 ONNX 的输出是 `[1, 5, 8400]`，不能使用现有九输出后处理。
本次选用同一训练权重的历史 Rockchip 优化导出 `best0702.onnx`，SHA256：

```text
0b79e793203aeab5b246ed267b062ad3c4501ec29b0a5320d60972ed3ed16509
```

输入为 1×3×640×640，三尺度分别输出 64 通道 DFL、1 通道置信度及 1 通道分数和。
使用 Toolkit2 2.3.2 和原始 `Antenna_20.txt` 清单的全部 49 张校准图片执行官方
转换流程（均值 0、标准差 255、INT8）。

```bash
python convert_antenna.py /path/to/best0702.onnx /path/to/Antenna_20.txt best_rk3588.rknn --target rk3588
```

数据清单及图片原始文件不纳入仓库。导出后的板端模型 SHA256：

```text
f6379f75ad7aee49c90d094b591e219a9826782e5ff86a8120a05fa7b3f2c94f
```

## 交叉编译

```bash
cd rknn_validation
bash build.sh rk3588
bash build.sh rk3568
```

将 `install/rk3588/` 和目标平台的合适模型传到开发板，进入安装目录：

```bash
LD_LIBRARY_PATH="$PWD/lib" ./rknn_probe model.rknn 1
```

程序检查实际 Runtime 和驱动版本、640×640 RGB 输入、三尺度 9 个 INT8 输出、
类别数及张量大小，并使用标准 RKNN 输入/输出 API 运行三次 NPU 推理。
该诊断使用合成输入，用来验证环境与模型契约。

使用参考工程的 COCO 80 类模型进行诊断时，第二个参数为 `80`；不得将其作为
天线项目的生产模型。生产模型为单类别。

默认使用仓库的 Runtime 2.3.0，RK3588 实测可运行 Toolkit2 2.3.2 导出的参考模型。
若确需测试其他 SDK 包，使用 `RKNN_ROOT=/path/to/rknpu2`，保持其 `lib/` 和
`include/` 成套。系统自带的 Runtime 2.0.0b0 不应覆盖或混入应用依赖。

## 真实图像与零拷贝验收

```bash
LD_LIBRARY_PATH="$PWD/lib" ./antenna_static_test best_rk3588.rknn antenna.txt antenna.jpg
```

静态测试可传入任意多张图片。它使用实际项目的零拷贝推理及后处理源码，
先将 JPEG 解码后的 RGB 数据放入按 16 像素对齐的 DMA Buffer，
严格通过 RGA Letterbox 写入 RKNN 输入内存（测试不允许 CPU 回退），
并与独立普通 RKNN 推理上下文输出的检测结果逐次对照。
每张图片执行 3 次零拷贝；比较类别、框位置和置信度。

2026-12-01：RK3588，Runtime 2.3.0 / NPU driver 0.9.8，
全部 49 张校准图片与原工程的 antenna.jpg（共 50 张）均检出 1 个天线，
置信度 0.853586～0.941497，输出框合法，普通与零拷贝推理结果在规定误差内一致。
该结果是静态功能回归，不代表独立数据集上的检测精度或相机实时管线已经通过。
RK3568 通过 GCC 6.3.1 交叉编译，实际板端验证待补。

2026-12-02 Qt 集成回归：为保证 RK3588 RGA 填充的 DMA 地址兼容性，
RKNN 输入使用 DMA32 外部分配并绑定（RK3568 仍保留原分配方式）。新路径双平台交叉编译成功，
原 50 张样本再次全部通过严格硬件预处理、普通 API 与零拷贝结果对照。
