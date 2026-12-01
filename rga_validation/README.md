# RGA 双平台静态图像验证

本模块独立验证现有公共图像转换代码与 DMA 内存的兼容性，不依赖相机、Qt 或 NPU。
RK3588 使用 RGA handle 导入 DMA-BUF；RK3568 保留原有直接包装及静态链接方式。
两平台共享 `3rdparty/utils/image_utils.c` 和 RGA 1.10.5 头文件。

## 交叉编译

```bash
cd rga_validation
bash build.sh rk3588
bash build.sh rk3568
```

通过 `RK3588_SDK_ROOT` 或 `RK3568_CMAKE_TOOLCHAIN_ROOT` 指定自定义工具链路径。
安装目录为 `install/<soc>/`，不共用构建缓存。

RK3588 的测试程序使用 `$ORIGIN/lib` 查找同目录随包发布的 `librga.so`。
RK3568 的 Linaro 6.3.1 SDK glibc 为 2.23，现有 RGA 动态库需要
`GLIBC_2.29` 的 `exp` 符号，因此该平台的独立测试链接已有的 `librga.a`，
不通过忽略未定义符号来绕过这个差异。

## 板端验证

将对应平台的安装目录传到相应开发板，在目录下执行：

```bash
./rga_smoke
```

测试验证：

- DMA-BUF 导入、同步硬件转换、可见宽高和实际 stride 的区别。
- RGB 双颜色图的缩放与输出像素顺序。
- 2048×1230 YUYV 相机格式转 640×640 RGB、灰色背景填充、连续转换及坐标偏移。
- 现有公共 Letterbox API 的缩放与填充参数。
- 无效 stride、过小缓冲区、越界矩形被拒绝。

直接硬件测试调用 `convert_image_rga`，不允许 CPU 回退掩盖硬件错误。
最后必须出现 `PASS: RGA static image hardware validation` 且返回 0。
本阶段尚不测试海康相机真实数据或 RKNN 输入绑定。
