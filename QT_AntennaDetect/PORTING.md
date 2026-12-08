# 双平台 Qt 应用集成

## 平台与构建

现有 Qt Widgets 界面和公共业务源码保持共用，qmake 根据 `TARGET_SOC` 选择对应平台的工具链、RGA 链接方式、模型及设备配置。

```bash
cd QT_AntennaDetect
bash build.sh rk3588
bash build.sh rk3568
```

RK3588 使用 ELF2 Buildroot SDK 的 Qt 5.15.10，默认 qmake 为 `/home/elf/aarch64-buildroot-linux-gnu_sdk-buildroot/bin/qmake`。
RK3568 需要原 Buildroot Qt SDK（原工程记录 Qt 5.8.0）：可通过 `RK3568_QMAKE` 和 `RK3568_CMAKE_TOOLCHAIN_ROOT` 指向匹配的 SDK 和 C/C++ 工具链。
不应使用 RK3588 的 Qt SDK 代替 RK3568 原 Qt 环境进行回归。

生成的 `install/<soc>/` 目录包含应用、运行脚本、私有 RKNN / RGA / MVS / OpenCV 库及相应模型。
两平台的安装模型路径统一为 `yolov8_model/best.rknn`，保持各自实际权重；ResMLP 使用共同权重。
Qt 核心库及平台插件由目标板自身的 Qt 环境提供，不覆盖系统库。

## 设备配置与运行

`platforms/<soc>/qt-device.ini` 构建时复制到对应安装目录。配置显示后端、窗口大小、相机索引及模型路径。
`[camera]` 中的 `pixel_format` 可设为 `bayergr8` 或 `yuyv422`。`binning` 指定水平与垂直合并倍率，
`frame_driven=true` 时由 RGA 新帧唤醒独立检测线程，`poll_interval_ms` 用于定时模式。`exposure_us` 指定手动曝光时间，填 `0` 使用自动曝光。
`direct_rgb_input=true` 让相机生成的 640×640 RGB888 直接写入 RKNN 输入缓冲区。关闭该项时采用常规颜色转换和 RGA 输入路径。
ELF2 RK3588 的配置为 BayerGR8、4×4 合并、5000 µs 曝光和新帧唤醒检测。BayerGR8 由 OpenCV 去马赛克并直接写入 RGB888 DMA 缓冲区，随后由 RGA 缩放和补边。
缺少相机配置项时，应用采用 YUYV422、2×2 合并、自动曝光和 100 ms 定时取帧。ELF2 上可通过 `pixel_format=yuyv422`、`exposure_us=0`、`frame_driven=false` 和 `poll_interval_ms=30` 回到此前的 4×4 YUYV422 定时配置。
ELF2 的 USB 2.0 实测 BayerGR8 输出 1024×614、每帧 628736 字节。30 秒带屏测试收到 923 帧并全部完成 RGA，697 帧完成 YOLO 检测，约 23.19 FPS，零推理失败。
RK3588 实测 DSI 为 1024×600，EGLFS 可用；RK3568 的 linuxfb 配置待旧 SDK 和实板回归。
目前保留历史标定代码但不使用未确认的物理坐标矩阵，外部设备为离线状态；Qt 不打开物理串口或发送控制指令。
`serial/mode=offline` 用于标明当前验收配置，不是外部输出启用开关。

将完整安装目录拷贝到对应板端，从目录中执行：

```bash
./run.sh
```

应用启动自动加载对应平台的 YOLO 和 ResMLP 权重，相机直到用户启动预览/检测时才初始化，静态图片或视频不依赖相机。

## 独立 Qt 验收

```bash
./run.sh --smoke-static
./run.sh --smoke-video
./run.sh --smoke-camera
```

静态测试在实际窗口中加载原工程图片、触发检测按钮并保存界面预览；视频测试生成临时 MJPEG 视频、通过实际 Qt 定时器检测并检查 EOF 清理；
相机测试在实际 Qt 窗口运行两轮 5 秒，验证相机、DMA、RGA、NPU、绘制及停止重启。
可通过 `QT_QPA_PLATFORM=offscreen` 进行不占用屏幕的静态回归。预览截图仅保留在本地，不纳入 Git。
实时采集、检测、绘制及跳帧的统一测量方法和历次结果见 [性能记录](PERFORMANCE.md)。

## 2026-12-02 验收记录

| 项目 | 结果 |
|---|---|
| RK3588 Qt 5.15.10 交叉编译 | 通过 |
| RK3588 EGLFS 1024×600 屏幕 | 通过 |
| 静态样本与按钮触发推理 | 1 个检测结果，置信度 0.937776 |
| 应用重新启动静态回归 | 连续 10/10 通过 |
| MJPEG 本地视频 | 8/8 帧推理、EOF 清理成功 |
| 真实相机 Qt 定时器检测 | 两轮各 38 帧，76/76 推理成功 |
| RKNN / Antenna_Visioner 独立模块 | 双平台重新交叉编译通过；RK3588 50 张静态样本对照通过 |
| RK3568 Qt 应用交叉编译 | 待补充原 Qt qmake / SDK |

集成中发现偶发 RGA 填充调度失败，板端驱动源码显示 RGA2 存在 32 位地址限制。
RK3588 采用 DMA32 外部输入缓冲区并通过 `rknn_create_mem_from_fd` 绑定 RKNN，保持硬件预处理与零拷贝，RK3568 保留原分配方式。
修复后连续 10 次进程启动及视频、相机测试均通过，RGA 调度错误日志计数未增加。

真实试验台标定、外部设备及 RK3568 实板回归仍未验证；当前仅为视觉应用的实物软件验收。
