# RK3568 / RK3588 天线视觉检测系统

基于 Qt Widgets、海康工业相机、OpenCV、Rockchip RGA 和 RKNN 的嵌入式视觉检测工程。
项目由 [RK3568 原工程 QT_AntennaDetect](https://github.com/programmerlin/QT_AntennaDetect) 移植而来，采用同一套公共业务源码，
以独立的平台配置支持不同的 SoC、交叉编译工具链、模型和图像处理依赖。

本仓库适合学习 Rockchip Linux 交叉编译、工业相机采集、DMA 内存管理、RGA 图像预处理、NPU 推理和 Qt 界面集成。

## 最新进度

2026-12-15，ELF2 RK3588 已部署目标丢失保持版。启动后由操作员手动启用 CH7–CH10 下发。有效目标越过标定边界时按边界坐标计算电压，检测目标暂时无效时保持最后一组设定，恢复有效后自动续发。最新板端相机回归完成 329 帧推理，串口私有伪终端回归通过 47/47 项。

同日已完成电源响应和运动聚焦现场实验。实测确认，板端正式版的电源响应能跟上本次运动实验中的控制电压更新。 [部署与测试详情](PORTING_PROGRESS.md#当前进度2026-12-16)

在其他设备上，可以查看 GitHub 的 `main` 分支。已有本地副本可执行 `git pull --ff-only origin main` 获取已发布的源码、模型和进度记录。

## 1. 项目功能

- 使用海康 MVS SDK 采集工业相机图像，支持相机预览、检测及启停。
- 支持静态图片、已支持的本地视频格式及实时相机图像的 YOLOv8 天线检测。
- 通过 DMA Buffer Pool 管理图像缓冲区，借助 RGA 硬件实现格式转换、等比例缩放及 Letterbox 预处理。
- 使用 RKNN Runtime 在 Rockchip NPU 上运行平台对应的 INT8 模型，输出检测类别、置信度和边界框。
- 使用 Qt Widgets 显示图像、检测结果和状态，提供图像加载、保存以及基础图像处理功能。
- 保留独立 ResMLP 数值推理和 Serial_Modbus 通信模块，分别通过离线数值测试和虚拟串口测试学习相关接口。

**RK3588 默认启动时不打开电源串口。** 匹配现场标定并识别到单个有效实时目标后，可手动启用 [CH7–CH10 电压下发](Serial_Modbus/README.md)。RK3568 继续离线。

## 2. 软件架构

```mermaid
flowchart TD
    CAM[海康 USB 工业相机] --> MVS[MVS SDK 回调采集]
    MVS --> POOL[DMA Buffer Pool]
    POOL --> RGA[RGA 格式转换与缩放]
    RGA -->|RK3588 实时相机：共享 DMA| NPU
    RGA --> CV[OpenCV RGB 工作图像]
    FILE[本地图片 / 视频] --> CV
    CV --> VIS[Antenna_Visioner]
    VIS --> PRE[RGA 预处理与 RKNN 输入缓冲区]
    PRE --> NPU[RKNN NPU 推理]
    NPU --> POST[YOLO 后处理]
    POST --> UI[Qt Widgets 图像与检测结果显示]
```

数据链路中的关键设计：

- DMA 内存池统一管理缓冲区的分配、归还和同步，减少反复申请内存的开销。
- RK3588 实时相机默认由 RKNN 直接读取 RGA 输出的 RGB888 DMA32 缓冲区，中间不再由应用复制像素。设 `camera/shared_dma=false` 可恢复 RGB 拷贝输入，RK3568 保持原路径。
- OpenCV 绘制和 Qt 显示使用独立的 RGB 工作图。静态图片、视频解码和图片保存仅在需要 BGR 的读写接口处换色，不能视作整条相机至屏幕链路零拷贝。

## 3. 目录结构与学习入口

| 目录 / 文件 | 用途 | 学习说明 |
|---|---|---|
| `platforms/` | 双平台工具链、qmake 与设备配置 | [RK3568](platforms/rk3568/)、[RK3588](platforms/rk3588/) |
| `dma_buffer_pool/` | DMA 内存池与资源生命周期管理 | [模块文档](dma_buffer_pool/README.md) |
| `rga_validation/` | RGA 图像处理的独立硬件回归 | [模块文档](rga_validation/README.md) |
| `rknn_validation/` | RKNN 模型与静态推理回归 | [模块文档](rknn_validation/README.md) |
| `USB_HikCamera/` | 相机 SDK、回调采集及图像转换 | [模块文档](USB_HikCamera/README.md) |
| `Antenna_Visioner/` | YOLO 视觉推理、后处理及模型资源 | [模块文档](Antenna_Visioner/README.md) |
| `ResMLP/` | 纯 C++ 数值推理及权重加载回归 | [模块文档](ResMLP/README.md) |
| `Serial_Modbus/` | Linux 串口、CRC 与虚拟串口回归 | [模块文档](Serial_Modbus/README.md) |
| `QT_AntennaDetect/` | Qt Widgets 应用、qmake 工程与运行脚本 | [构建和部署文档](QT_AntennaDetect/PORTING.md) |
| `3rdparty/` | 工程使用的第三方头文件、库和基础工具 | — |
| `PORTING_PROGRESS.md` | 各阶段移植、回归结果及待办 | [完整记录](PORTING_PROGRESS.md) |

建议先从独立模块入手，再阅读 Qt 应用。每个独立模块包含自己的构建脚本和测试入口，无需一次调试整个系统。

## 4. 开发环境与平台兼容性

| 项目 | RK3568 | RK3588（ELF2） |
|---|---|---|
| 编译架构 | AArch64 | AArch64 |
| 工具链 | Linaro GCC/G++ 6.3.1 | Buildroot GCC/G++ 12.3.0 |
| Qt 环境 | 原工程 Qt 5.8.0 | Qt 5.15.10 |
| RGA 链接 | 静态库 | 动态库 |
| YOLO 模型资源 | 原 `best.rknn` | `best_rk3588.rknn` |
| 独立模块交叉编译 | 已验证 | 已验证 |
| 完整 Qt 应用/实板 | 原 Qt SDK、实板回归待补 | 已通过视觉软件功能验证 |

当前 RK3588 实测环境还包括 Linux 5.10.209、RKNN Runtime 2.3.0、NPU 驱动 0.9.8、RGA 1.10.5、
OpenCV 3.4.5 和海康 MVS SDK 4.7.0.3。显示环境为 1024×600 DSI / Qt EGLFS。
这些是已验证的组合，不表示所有 RK3588 开发板的系统镜像和设备节点都相同。

### 构建前准备

- Linux 主机或虚拟机，安装 Bash、GNU Make 和 CMake 3.10 或以上版本。
- 与目标板系统匹配的 AArch64 交叉编译工具链；构建 Qt 应用时，还需要相同平台的交叉编译 Qt SDK。
- 目标板具备对应的驱动、Qt 运行库与显示插件；实时相机功能需要相机与适配的 MVS 运行库。

工具链默认路径集中在 `platforms/<soc>/toolchain.sh`，在其他机器上建议通过环境变量覆盖：

| 变量 | 用途 |
|---|---|
| `RK3588_SDK_ROOT` | RK3588 Buildroot SDK 根目录 |
| `RK3588_QMAKE` | 可选，RK3588 Qt SDK 的 qmake 路径 |
| `RK3568_CMAKE_TOOLCHAIN_ROOT` | RK3568 原 Linaro 工具链根目录 |
| `RK3568_QMAKE` | RK3568 对应 Qt SDK 的 qmake 路径 |
| `JOBS` | 可选，编译并行任务数，默认 4 |

## 5. 快速开始（RK3588）

### 5.1 获取源码并交叉编译

在具有仓库访问权限的 Linux 开发环境中：

```bash
git clone https://github.com/programmerlin/RK3588_AntennaDetect.git
cd RK3588_AntennaDetect

# 替换成实际安装的 SDK 路径
export RK3588_SDK_ROOT=/path/to/aarch64-buildroot-linux-gnu_sdk-buildroot
bash QT_AntennaDetect/build.sh rk3588
```

编译产物位于 `QT_AntennaDetect/install/rk3588/`。打包目录包含对应平台的模型、应用私有依赖库、设备配置和 `run.sh`。
不需要覆盖开发板的系统库；Qt 核心运行库由目标板自身的 Qt 环境提供。

### 5.2 部署到目标板

将完整的安装目录传到开发板的独立目录，例如 `~/AntennaDetect/`。也可以通过已配置的 SSH 连接传输：

```bash
# 替换为自己的开发板账号和地址
BOARD='your-user@your-board-ip'
ssh "$BOARD" 'mkdir -p "$HOME/AntennaDetect"'
tar -C QT_AntennaDetect/install/rk3588 -cf - . \
  | ssh "$BOARD" 'tar -xf - -C "$HOME/AntennaDetect"'
```

在开发板终端进入应用目录：

```bash
cd ~/AntennaDetect
./run.sh
```

程序会自动加载打包好的模型。可以先加载 `yolov8_model/antenna.jpg` 并点击 YOLO 检测体验静态图像功能；
接好兼容相机后可使用开始/停止检测按钮验证视觉采集。
`qt-device.ini` 管理显示后端、窗口大小、相机索引和模型路径，详见 [Qt 部署文档](QT_AntennaDetect/PORTING.md)。

实时相机支持像素到毫米的平面标定。点击主界面右上角「相机标定」，用 9 个点拟合、4 个点独立验算，每个位置采集 30 帧。详见[标定点位和操作说明](QT_AntennaDetect/CALIBRATION.md)。

### 5.3 运行软件回归测试

在板端安装目录执行：

```bash
# 静态样本，无需连接相机
QT_QPA_PLATFORM=offscreen ./run.sh --smoke-static

# 本地视频测试
./run.sh --smoke-video

# 相机已经连接且未被其他程序占用时
./run.sh --smoke-camera
```

测试程序在回归完成后自动退出。正常使用界面请直接运行 `./run.sh`。

### 5.4 RK3568 构建

有匹配的 RK3568 Qt SDK 与工具链时，可使用相同工程：

```bash
export RK3568_CMAKE_TOOLCHAIN_ROOT=/path/to/rk3568-gcc-toolchain
export RK3568_QMAKE=/path/to/rk3568-qt-sdk/bin/qmake
bash QT_AntennaDetect/build.sh rk3568
```

两平台的编译缓存、安装目录和模型保持独立。RK3568 完整 Qt 应用尚需原 SDK 和目标板验证，不应使用 RK3588 的 Qt SDK 代替。

## 6. 推荐学习顺序

1. **Linux 交叉编译与内存管理**：阅读 `platforms/` 和 `dma_buffer_pool/`，了解目标平台、DMA 缓冲区及资源释放。
2. **图像预处理**：阅读 `rga_validation/`，掌握图像格式、stride、缩放和硬件回归的概念。
3. **静态 NPU 推理**：阅读 `rknn_validation/`，理解模型输入输出、INT8 量化与推理结果验证。
4. **相机和视觉模块**：阅读 `USB_HikCamera/`、`Antenna_Visioner/`，理解采集线程、缓冲队列与视觉推理接口。
5. **独立辅助模块**：通过 `ResMLP/` 和 `Serial_Modbus/` 的离线测试学习数值推理、资源管理和通信协议校验。
6. **Qt 集成**：阅读 `QT_AntennaDetect/PORTING.md`，了解模型加载、图像显示、事件循环及设备配置。

各模块均可从仓库根目录按以下形式独立构建，例如：

```bash
bash dma_buffer_pool/build.sh rk3588
bash rga_validation/build.sh rk3588
bash rknn_validation/build.sh rk3588
```

其他模块使用相同的平台参数。具体测试依赖、安装目录和验收方法请参照各模块文档。

## 7. 当前实测结果（截至 2026-12-04）

| 测试项目 | RK3588 实测结果 |
|---|---|
| DMA / RGA / RKNN 模块 | 独立功能回归通过 |
| 静态模型对照 | 50 张已有样本通过，普通与零拷贝推理结果对照一致 |
| 海康相机持续采集 | USB 2.0 速率基线约 7.4 FPS |
| 联合视觉推理 | `detect_once` 平均耗时约 21.2 ms |
| ResMLP 离线数值回归 | 5/5 原数值测试通过，权重异常处理通过 |
| Serial_Modbus 虚拟串口回归 | 14/14 检查通过 |
| Qt 静态样本检测 | 检出 1 个天线，置信度约 0.937776 |
| Qt 启动稳定性 | 连续 10/10 次重启通过 |
| Qt MJPEG 视频回归 | 8/8 帧推理与结束资源清理通过 |
| Qt 相机回归 | 两轮共 76 帧推理成功 |
| 实际屏幕操作 | 用户接屏测试显示与相应功能正常 |

上述数值来自已有板端功能回归，不是独立评测集准确率或所有开发板的性能保证。
USB 3.0、NPU 调度和整机长期稳定性尚待系统性评估。

详见 [移植进度与验证记录](PORTING_PROGRESS.md)。

## 8. 常见问题

| 现象 | 检查方向 |
|---|---|
| qmake 或交叉编译器找不到 | 检查 `platforms/` 的对应 SDK 路径与环境变量 |
| 应用无法加载动态库 | 完整传输安装目录，并使用提供的 `run.sh` |
| RKNN 模型加载失败 | 确认模型与目标 SoC、Runtime 匹配，避免混用平台模型 |
| 屏幕无法显示 | 检查目标板 Qt 运行库、平台插件以及 `qt-device.ini` |
| 相机无法初始化 | 检查相机连接、相机索引、SDK 依赖和是否已有程序占用相机 |
| 设备重启后程序消失 | 不要将长期使用的应用仅部署在 `/tmp`，该目录可能为临时文件系统 |

第三方库及工具的使用、复制和分发须遵守各自的授权条款。本仓库保留已有模型资源供工程回归使用，
不包含完整训练数据集或现场采集的私有预览图片。

---

项目持续维护。欢迎在学习过程中提交问题和可复现的错误日志，帮助完善双平台适配与文档。
