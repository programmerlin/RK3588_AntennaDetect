# Antenna_Visioner 双平台联合推理

## 构建与部署

```bash
cd Antenna_Visioner
bash build.sh rk3588
bash build.sh rk3568
```

构建和安装目录按 SoC 隔离。`install/<soc>/yolov8_model/best.rknn` 由 CMake 选择相应平台的模型：
RK3568 使用 `model/yolov8/best.rknn`，RK3588 使用 `model/yolov8/best_rk3588.rknn`。
安装包包括相机 SDK、RKNN Runtime、OpenCV 及平台所需的 RGA 依赖，无需覆盖系统库。

拷贝完整安装目录到对应板端，从安装目录运行：

```bash
export LD_LIBRARY_PATH="$PWD/lib:$PWD/lib/ThirdParty${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./Antenna_Visioner_demo image
./Antenna_Visioner_demo camera 0 5 3
```

静态测试无需打开相机：测试原工程天线图片、黑色无目标图像、非连续 Mat 及无效输入后的结果清理。
相机测试参数为设备索引、每轮有效采集秒数和轮数；每轮先等待 2 秒自动曝光稳定，随后检查实际帧、推理结果、
两级 DMA 池归还及重复启停。每轮必须至少检出一次天线；现场检测率及置信度单独记录，不等同于模型准确率。
测试不连接或驱动外部控制设备。

## 图像接口与数据流

- `HikCamera::get_converted_frame` 输出 640×640 RGB888；显示和绘制使用 RGB 工作图。
- `Antenna_Visioner::detect_once_rgb` 的输入输出均为 RGB `CV_8UC3`，支持普通、非连续 Mat；绘制后的坐标与传入 Mat 一致。已有 BGR 调用方须先转换为 RGB。
- `get_rga_mat` 返回预分配的 RGB 显示/工作 Mat。真实推理输入 DMA 由 `Antenna_Visioner` 内部管理，
  按图像尺寸和 16 像素 stride 对齐复用，不再把任意 Mat 与不匹配的 fd 混用。
- 普通图像路径复制 RGB 像素到私有 DMA 后完成缓存同步，RGA 硬件 Letterbox 直接写入 RKNN 输入内存。相机共享 DMA 路径直接使用 RGA 的输出，不需要上述输入预处理。
  这不等于整个采集链路完全零拷贝（相机到 OpenCV 显示仍保留复制）。
- Qt 集成回归后，RK3588 的 RKNN 输入改用 DMA32 外部分配并绑定，兼容 RGA2 地址限制；RK3568 沿用 Runtime 内部分配。

输出的 `visioner_static.jpg`、`visioner_camera.jpg` 仅为板端本地验收预览，不纳入 Git。

## 当前验证结果（2026-12-01）

RK3588 上静态样本置信度 0.937776，负样本、stride 和结果清理测试均通过。
海康相机拍摄手机显示的天线样本，三轮共 111 次推理（7.4 FPS），36 帧输出检测框；
各轮均有输出，无格式或转换错误、无 CPU 回退、DMA 池完整归还。
实测 `detect_once` 平均约 21.2 ms、最大 28.8 ms。手机模拟取景不代表真实试验台检测精度，后续需实地回归。

| 平台 | 交叉编译 | 相机联合推理 |
|---|---|---|
| RK3568 | 通过 | 待实板回归 |
| RK3588 | 通过 | 手机样本模拟通过；真实试验台待回归 |
