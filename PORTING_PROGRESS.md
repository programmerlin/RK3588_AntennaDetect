# RK3568 / RK3588 双平台移植进度

基准：原 RK3568 工程 `75517b4`。保留相机、推理、内存池、ResMLP、Modbus 和 Qt 的公共业务源码。

工作节奏：每次只适配一个模块；RK3588 实际板端验证通过、RK3568 交叉编译回归
（可验证的范围内）、记录结果并更新移植仓库后，再开始下一个模块。
2026-12-01 用户确认 RK3568 实物板暂不可用，所有尚未执行的板端回归保持待验证，
后续集中补测。不修改原 RK3568 远程仓库，不将未执行的测试标记为通过。

| 阶段 | 模块 | 状态 |
|---|---|---|
| 1 | 公共工具链配置与 DMA 内存池 | 双平台交叉编译、RK3588 实际板端验证通过；待 RK3568 板端回归 |
| 2 | RGA 静态图像处理 | 双平台交叉编译、RK3588 硬件验证通过；待 RK3568 板端回归 |
| 3 | RKNN 静态推理与模型转换 | 双平台交叉编译；RK3588 天线模型、静态零拷贝验证通过；待 RK3568 板端回归 |
| 4 | 海康 USB 相机 | 未开始 |
| 5 | Antenna_Visioner 联合推理 | 未开始 |
| 6 | ResMLP | 未开始 |
| 7 | Serial_Modbus | 未开始 |
| 8 | Qt 应用集成及设备配置 | 未开始 |
| 9 | 整机回归与 RK3588 性能优化 | 未开始 |

## 阶段 1：DMA 内存池

- 两个平台分别选择工具链，编译和安装目录按 SoC 隔离。
- DMA 默认 Heap 继续使用 `/dev/dma_heap/system-uncached-dma32`，允许显式传入其他节点。
- 修复内存池销毁时传入映射地址错误的问题，以及 DMA 分配和映射失败后的文件描述符回收。
- DMA 独立构建不再链接无关的 RKNN、RGA 和海康依赖库。
- 暂不改动 Qt、相机、YOLO 和其他业务模块。

### 验证

主机验证（Windows x86_64）：

- Bash 语法检查。
- 非法平台和不存在的编译器检查。
- 使用 C++14 编译 `dma_pool_logic_test`，依赖模拟分配器，验证分配/归还、参数检查、异常回滚及实际传入的释放地址。

Linux 开发环境（使用对应板卡 SDK）：

```bash
cd dma_buffer_pool
bash build.sh rk3588
```

RK3568 使用 `bash build.sh rk3568`。两平台分别得到 `install/<soc>/`。

2026-12-01：通过 Ubuntu 虚拟机验证 ELF2 Buildroot GCC/G++ 12.3.0、Qt 5.15.10、
CMake 3.22.1。RK3588 静态库及两个 AArch64 测试程序已交叉编译成功，
Linux 原生模拟测试也通过。

2026-12-01：从现有 RK3568 开发资料恢复 Linaro GCC/G++ 6.3.1 到 ELF2 虚拟机的独立目录。
通过 `RK3568_CMAKE_TOOLCHAIN_ROOT` 指定原版工具链，RK3568 的两个测试程序和静态库
均交叉编译成功，已验证输出为 AArch64 ELF。两套 SDK 及编译缓存保持隔离；
实际 RK3568 硬件验证仍需连接对应开发板。

RK3588 实际开发板信息（SSH 只读查询）：

- 型号：ELF 2 Board（rockchip,rk3588）。
- 内核：Linux 5.10.209 #26，AArch64，Buildroot。
- NPU 驱动：v0.9.8；RGA multicore 驱动：v1.3.3。
- 默认 DMA Heap `/dev/dma_heap/system-uncached-dma32` 存在。

2026-12-01：在真实 RK3588 板上运行两项测试均返回 0。
`dma_pool_logic_test` 输出 `PASS: DMA pool logic (mock allocator)`；
`dma_pool_smoke` 输出 `PASS: DMA allocation, mapping, cache sync, reuse and cleanup`。
5 轮、3 种图像格式的 DMA 池分配、读写、同步、重复归还及释放全部通过，
无 FD 残留。无效 Heap 测试中的错误提示为预期输出。

将对应安装目录传到相应开发板，进入目录执行：

```bash
uname -a
ls -l /dev/dma_heap/
chmod +x dma_pool_logic_test dma_pool_smoke
./dma_pool_logic_test
./dma_pool_smoke /dev/dma_heap/system-uncached-dma32
```

两项测试均要输出 PASS 且退出码为 0。若测试失败，记录完整日志，先在本阶段修复。

| 平台 | 交叉编译 | 板端逻辑测试 | 实际 DMA 测试 |
|---|---|---|---|
| RK3568 | 通过 | 待验证 | 待验证 |
| RK3588 | 通过 | 通过 | 通过 |

第一阶段已满足当前 RK3588 验收标准，可以更新移植仓库；下阶段仅增加 RGA 静态图像处理验证。

第一阶段已推送：`d28acd9`（新 RK3588_AntennaDetect 仓库 main）。

## 阶段 2：RGA 静态图像处理

- 保留公共 RGA 1.10.5 库和预处理源码，RK3588 使用 handle 导入，RK3568 保留直接包装。
- 公共转换代码按实际 width/height stride 和缓冲区容量计算、校验。
- 增加 YUYV422 输入格式、同步硬件转换及严格硬件测试入口。
- RK3568 独立测试采用现有静态库；GCC 6.3.1 的 glibc 2.23 无法满足共享动态库的
  `exp@GLIBC_2.29`，RK3588 仍使用动态库。
- 独立测试不依赖 Qt、NPU 或相机设备，真实相机集成将在后续验证。

构建及运行方法见 `rga_validation/README.md`。

板端实测 RGA API：v1.10.5；硬件：RGA_2_Enhance、RGA_3；驱动：v1.3.3。
硬件直接检验 RGB/stride、2048×1230 YUYV422→640×640 RGB（红蓝通道、灰色填充）、
公共 Letterbox API 和异常参数全部通过，退出码 0。

| 平台 | 交叉编译 | 实际 RGA 像素与 DMA 互操作 |
|---|---|---|
| RK3568 | 通过（静态链接） | 待验证 |
| RK3588 | 通过（动态链接） | 通过 |

下阶段为 RKNN 静态推理与 RK3588 专用天线模型转换。

第二阶段已推送：`ec3d235`（新 RK3588_AntennaDetect 仓库 main）。

## 阶段 3：RKNN 静态推理与模型转换

- 板端系统自带 Runtime：2.0.0b0；应用私有库 Runtime：2.3.0。
- 板端 NPU 驱动：0.9.8；虚拟机 Toolkit2：2.3.2。
- 双平台 `rknn_probe` 交叉编译通过。
- RK3588 参考 COCO 80 类模型为 RK3588 + INT8、9 输出，能通过现有 Runtime 2.3.0
  完成版本查询、标准张量输入、重复 NPU 推理以及全部 9 个输出读取。
- 用户提供原训练模型及 49 张校准图片。普通 ONNX 为单输出，
  使用同权重的历史 Rockchip 优化导出 `best0702.onnx` 保持原 9 个输出结构。
- 使用独立 Toolkit2 2.3.2 Python 环境转换 INT8 RK3588 模型
  `Antenna_Visioner/model/yolov8/best_rk3588.rknn`，不覆盖原 RK3568 模型。
- 现有零拷贝推理增加张量契约检查、实际 stride/容量检查、NC1HWC2 解包和失败资源释放；
  修复 INT8 分数初始化可能导致丢失检测的问题。
- 在 RK3588 真实 NPU 上，49 张校准图片和原工程 1 张测试图片均检出 1 个天线，
  每张 3 次零拷贝与独立普通输入/输出推理对照通过，RGA 硬件路径不允许 CPU 回退。
  共 50 张静态图片，置信度 0.853586～0.941497。量化数据不是独立评测集。
- RK3568 的诊断与真实静态测试程序均使用原 GCC 6.3.1 交叉编译成功，
  保留实板回归待办。

转换脚本、模型校验值和复测方法见 `rknn_validation/README.md`。
阶段 3 已满足 RK3588 当前验收标准；后续阶段为海康 USB 相机。
