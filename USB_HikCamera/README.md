# USB 海康工业相机双平台移植

## 构建

```bash
cd USB_HikCamera
bash build.sh rk3588
bash build.sh rk3568
```

构建产物在 `install/<soc>/`。安装目录包含 MVS SDK 及其 ThirdParty 依赖，
OpenCV 基础图像库，以及对应平台的 RGA（RK3568 静态、RK3588 动态）。
无需替换板上的系统库。

## 板端测试

将完整的 `install/rk3588/` 拷贝到目标板。相机建议使用 USB3.0 HOST，
将镜头对准具有光照和物体的场景，执行：

```bash
export LD_LIBRARY_PATH="$PWD/lib:$PWD/lib/ThirdParty${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./usb_hikvisioner_demo
./hik_camera_smoke 0 5 3
./hik_camera_smoke 0 30 1
```

第一个示例测试 MVS 同步采集和软件 RGB 转换（连续采集至少 2 秒以等待自动曝光）；第二个示例测试实际回调采集、
DMA 内存池、RGA 硬件 YUYV422→640×640 RGB Letterbox、重复启停、内存池归还
以及图像保存。参数为设备索引、每轮时长（秒）、轮数。
第三条命令进行 30 秒持续采集检查。
验收要求各轮预热后均有有效帧、无格式/转换错误、无软件回退，停止后每个池的 4 个缓冲区全部可回收。
保存的 `hikvision_image.jpg` 和 `hik_camera_smoke.jpg` 是本地板端预览，不纳入 Git。

## 实物验证记录

ELF2 RK3588 + MV-CH100-60UC，2026-12-01：MVS 4.7.0.3、输入 2048×1230 YUYV422、
输出 640×640 RGB888。USB 480 Mb/s 下运行三轮 5 秒及一轮 30 秒测试，RGA 硬件转换均无错误。
持续采集 224 帧，消费 223 帧（7.43 FPS）；更高速 USB3.0 实际性能待复测。

| 平台 | 交叉编译 | 实物相机采集 |
|---|---|---|
| RK3568 | 通过 | 待回归 |
| RK3588 | 通过 | 通过 |
