# Gemini 305 驱动与采集工具

此目录可单独复制构建，无需 ArmGS 主程序、ROS 或系统安装的 Orbbec SDK。
Linux 下需要 CMake 3.21+、Ninja、dpkg-deb、C++20 编译器。以下命令均从 cameras/g305 执行。

## 本机

```sh
cmake --preset native
cmake --build --preset native --target package
ctest --test-dir build/native --output-on-failure
build/native/g305 --list
build/native/g305 --capture captures/001
```

首次配置从 [Orbbec 官方发布页](https://github.com/orbbec/OrbbecSDK_v2/releases/tag/v2.10.6) 获取匹配目标架构的 2.10.6 deb，校验 SHA-256，仅解包至构建目录。离线时可提前将对应 deb 放到 build/native/sdk.deb 或 build/jetson/sdk.deb。

## Jetson

在 x86_64 Ubuntu 上安装 g++-aarch64-linux-gnu 后执行：

```sh
cmake --preset jetson
cmake --build --preset jetson --target package
```

将 build/jetson/ 下的 tar.gz 复制到 Jetson，在目标机执行：

```sh
tar xf ArmGS-G305-0.0.1-Linux-aarch64.tar.gz
cd ArmGS-G305-0.0.1-Linux-aarch64
bin/g305 --list
bin/g305 --capture captures/001
```

保留 bin 和 lib 相对位置。包内含 SDK、扩展、配置和许可证，仍需系统提供兼容的 glibc、libstdc++ 和设备权限。当前 GCC 13 交叉构建的程序要求 GLIBC_2.34 和 GLIBCXX_3.4.32。若版本不足，可在 Jetson 上使用 native 预设重新构建。USB 权限不足时先检查包中 share/99-obsensor-libusb.rules，按目标系统策略安装并重新插拔相机。

## 采集格式

连接一台 Gemini 305（PID 0840 或 0841）。请求 848×530、30 FPS 的 RGB 和 Y16，开启帧同步，软件对齐深度到彩色视角。每次指定新的输出目录，已有目录不会覆盖。写入中断可能留下部分文件。

- color.ppm 为 RGB8。
- depth.pgm 为 16 位大端 PGM。像素值乘 mm_per_unit 得到毫米深度。
- camera.csv 保存彩色相机内参、尺寸、深度比例和两帧的设备时间戳（微秒）。

离线测试覆盖命令行、驱动状态、合成 RGB-D 编码、元数据和目录保护。接入实机后需核验固件支持的流配置、深度对齐和时间戳。此工具不采集机械臂位姿。

## 连续采集

```sh
build/native/g305 --capture captures/session01 --count 10 --profile 848 530 30
```

只启动一次相机。多帧按 0、1、2 等子目录保存，单帧保持原目录结构。参数依次为宽、高、帧率，须同时受彩色流和深度流支持。同步写盘可能跳帧，count 表示保存数量。采集接口不保证返回机械臂停止后的首帧。

## C++ 接口

根工程打开 ARMGS_WITH_G305 后，在相机子目录加载之后使用 `target_link_libraries(my_app PRIVATE ArmGS::G305)`。仅需帧类型和保存功能时链接 ArmGS::Camera。自定义可执行文件随包部署时也应设置 INSTALL_RPATH 为 `$ORIGIN/../lib`。

```cpp
#include <armgs/camera/g305.hpp>

void sample() {
    armgs::G305 camera;
    camera.start({848, 530, 30});
    auto first = camera.capture();
    auto second = camera.capture();
    camera.stop();
    armgs::save_frame(first, "captures/first");
    armgs::save_frame(second, "captures/second");
}
```

帧独立持有 RGB8 和小端 Y16 数据。单线程串行调用，异常通过 std::exception 报告。析构时自动停止，显式 stop 可报告停止错误。

## SDK 来源

以下配置参数可用于独立构建和根工程。切换来源时建议使用不同构建目录。

- AUTO 默认校验并解包官方 SDK，随包安装运行库和扩展。
- `-DARMGS_SDK_PROVIDER=LOCAL -DARMGS_ORBBEC_ROOT=/absolute/sdk` 指向含 include 和 lib 的目标架构 SDK，打包时复制 SDK 运行库及已有扩展。
- `-DARMGS_SDK_PROVIDER=SYSTEM` 使用 CMake 搜索路径中的 SDK，目标机需自行提供 SDK 运行库及扩展。
