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
`direct_rgb_input=true` 让相机生成的 640×640 RGB888 进入 RKNN RGB 输入路径。关闭该项时采用常规颜色转换和 RGA 输入路径。
RK3588 默认启用 `shared_dma=true`（同时要求 `frame_driven=true` 和 `direct_rgb_input=true`），由 RKNN 直接读取 RGA 的 RGB888 输出 DMA 缓冲区。检测线程保留缓冲区直至推理调用和显示工作图读取完成，Qt 显示仍使用独立图像。
将 `shared_dma` 设为 `false` 可恢复 RGB 拷贝输入；也可通过 `ANTENNA_SHARED_DMA=0 ./run.sh` 临时切换。RK3568、静态图片和本地视频不使用相机共享 DMA 路径。
应用内部的三通道工作图统一为 RGB。相机预览直接构建 `QImage::Format_RGB888`，仍保留独立工作图和显示用深拷贝。图片和本地视频读取后转为 RGB，调用 OpenCV 保存彩色图片前转回 BGR。
ELF2 RK3588 的配置为 BayerGR8、4×4 合并和新帧唤醒检测。BayerGR8 由 OpenCV 去马赛克并直接写入 RGB888 DMA 缓冲区，随后由 RGA 缩放和补边。
使用 USB 3.0 模式时，先把海康 MV-CH100-60UC 接到 ELF2 的 USB 3.0 Type-A 口，再以 root 运行 `./run.sh`。脚本确认相机在 `fcd00000.usb` 主控上以 5000 Mbit/s 连接，应用运行期间将 DDR 最低频率设为至少 1560 MHz，并把 PHP 通路的访存优先级设为 5。程序退出时恢复这两项设置。
`usb3_exposure_us=3000` 为匹配到的 USB 3.0 相机指定 3 ms 手动曝光。设为 `500` 时使用 0.5 ms，此档在整机上实测约 35.6 FPS。USB 2.0、其他相机和直接启动可执行文件使用独立的 `exposure_us=5000`。删除 `usb3_exposure_us` 或将其设为 `0` 可停用该模式。曝光对真实目标的检出效果需用现场光照验证。
缺少相机配置项时，应用采用 YUYV422、2×2 合并、自动曝光和 100 ms 定时取帧。ELF2 上可通过 `pixel_format=yuyv422`、`exposure_us=0`、`frame_driven=false` 和 `poll_interval_ms=30` 回到此前的 4×4 YUYV422 定时配置。
ELF2 的 USB 2.0 实测 BayerGR8 输出 1024×614、每帧 628736 字节。30 秒带屏测试收到 923 帧并全部完成 RGA，697 帧完成 YOLO 检测，约 23.19 FPS，零推理失败。
RK3588 实测 DSI 为 1024×600，EGLFS 可用；RK3568 的 linuxfb 配置待旧 SDK 和实板回归。
实时相机可在「相机标定」中配置 9 个拟合点和 4 个独立验证点。操作与存储位置见[平面标定指南](CALIBRATION.md)。在没有匹配的有效标定时仅显示像素，禁止电压下发。
部署新版本时一并更新安装包内的 OpenCV 库，标定增加 calib3d、features2d、flann、highgui。保留板上的 `calibration/` 目录。
`serial/mode=offline` 禁用电源下发。RK3588 的 `manual` 模式需要点击按钮并确认串口才开始连续写入。部署时保留已有标定，核对配置文件中的串口模式和设备名。详见[电源下发和模拟测试](../Serial_Modbus/README.md)。

将完整安装目录拷贝到对应板端，从目录中执行：

```bash
./run.sh
```

应用启动自动加载对应平台的 YOLO 和 ResMLP 权重，相机直到用户启动预览/检测时才初始化，静态图片或视频不依赖相机。

## 独立 Qt 验收

```bash
./run.sh --smoke-static
./run.sh --smoke-video
./run.sh --smoke-calibration
./run.sh --smoke-camera
```

静态测试检查红蓝色块显示、灰度和 PNG 保存回读，并在实际窗口中加载原工程图片、触发检测按钮及保存界面预览；视频测试生成临时 MJPEG 视频、通过实际 Qt 定时器检测并检查 EOF 清理；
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
