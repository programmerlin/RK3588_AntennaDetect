# ResMLP 双平台 CPU 推理

ResMLP 是纯 C++ CPU 模块，沿用原有模型结构、权重和数值计算路径。
本阶段仅验证软件推理及文件加载，无需连接相机、串口或外部设备。

## RK3588 上的 12.11 波控模型

RK3588 的 Qt 配置加载 `model/ResMLP_1211.weights`。新文件封装 128 基础宽度的网络、20 维特征的 StandardScaler 参数、Z = 3145 mm 和 CH7–CH10 的电压标定系数。工程保留旧 `model/ResMLP.weights` 供 RK3568 配置及原有数值测试使用。

实时相机以标定后的 X、Y 毫米坐标为输入。程序计算四个阵列中心的角度和距离特征，经标准化和推理得到四组正弦、余弦值，再计算相位。使用训练标签对应的四条二次曲线反解电压，标定区间为 0.2–14 V。同一通道如果存在两个相差 360° 的有效解，选择电压更接近区间中点的一个。界面只进行数值显示。

重新导出当前批次时提供 12.11 目录和实测的 `calibration_coefficients.csv`。脚本会用随模型提供的 87 组正弦、余弦结果校验推理，并将波控配置随权重写入同一文件。

```powershell
python -B ResMLP/tools/export_control_model.py ../12.11 <标定系数CSV路径> ResMLP/model/ResMLP_1211.weights
```

2026-12-12，RK3588 对照 173 组归档坐标，相位最大误差 0.002742°，电压最大误差 0.000092 V，单次解算约 1.15 ms。该结果衡量 C++ 部署与参考计算的差异。试验台定位和实际输出电压仍需用现场设备验证。

## 交叉编译

```bash
cd ResMLP
bash build.sh rk3588
bash build.sh rk3568
```

安装目录 `install/<soc>/` 包含静态库、头文件、原 `model/ResMLP.weights` 和两项测试程序。
不需要 PyTorch、RKNN Toolkit、NPU Runtime、RGA 或 Qt，也不需要重新转换权重。

将完整安装目录传到对应板端，从目录中执行：

```bash
./resmlp_test
./resmlp_loader_test
```

两项程序支持可选权重文件路径，默认读取 `model/ResMLP.weights`。
前者沿用原有五组数值基准和稳定性测试，后者检验正常加载、空文件、截断文件、缺失文件及恢复加载。
测试须全部通过且退出码为 0。

Linux 主机原生回归（不需要交叉编译器）：

```bash
cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Release
cmake --build build/host -j4
ctest --test-dir build/host --output-on-failure
```

## 实测记录（2026-12-01）

同一权重文件在 Linux 主机、RK3568 安装包和 RK3588 安装包的 SHA256 一致：

```text
c0c04f4d8563ab06534af38db34dfdb87da1438674f92d9107bad7cd150fe1ab
```

| 项目 | 结果 |
|---|---|
| Linux 主机 | 2/2 CTest 通过；原数值测试 5/5 通过 |
| RK3568 | GCC 6.3.1 交叉编译通过，实板待回归 |
| RK3588 | GCC 12.3.0 交叉编译和 ELF2 实板两项测试通过 |
| RK3588 原数值测试 | 5/5 通过；重复调用一致，70 次稳定性测试无异常 |
| RK3588 已知样本最大误差 vs 原 PyTorch 基准 | 0.000048（阈值 0.01） |
| RK3588 加载与异常文件处理 | 通过 |

上述数值回归与原工程已保存的基准比较，不代表外部设备或实物系统控制经过验证。
