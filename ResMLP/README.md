# ResMLP 双平台 CPU 推理

ResMLP 是纯 C++ CPU 模块，沿用原有模型结构、权重和数值计算路径。
本阶段仅验证软件推理及文件加载，无需连接相机、串口或外部设备。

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
