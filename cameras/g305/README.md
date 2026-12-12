# Gemini 305 驱动与采集工具

从 ArmGS 仓库根目录执行。相机目标可以独立构建，无需编译机械臂程序。构建基础配置位于仓库根目录，单独复制此目录不能构建。

```sh
bazel test //cameras/g305:all
bazel run //cameras/g305:g305 -- --list
bazel run //cameras/g305:g305 -- --capture "$PWD/captures/001"
bazel build --config=release //deploy:g305
bazel build --config=jetson //deploy:g305
```

发布包位于 bazel-bin/deploy/，解压后执行 bin/g305。保留 bin 和 lib 的相对位置。需要 USB 访问权限时检查包内 shared/99-obsensor-libusb.rules。仅在确认适合目标机后安装相应规则。

## 采集格式

连接一台 Gemini 305（PID 0840 或 0841）。请求 848×530、30 FPS 的 RGB 和 Y16，开启帧同步，软件对齐深度到彩色视角。每次指定新的输出目录，已有目录不会覆盖。写入中断可能留下部分文件。

- color.ppm 为 RGB8。
- depth.pgm 为 16 位大端 PGM。像素值乘 mm_per_unit 得到毫米深度。
- camera.csv 保存彩色相机内参、尺寸、深度比例和两帧的设备时间戳（微秒）。

离线测试覆盖命令行、驱动状态、合成 RGB-D 编码、元数据和目录保护。接入实机后需核验固件支持的流配置、深度对齐和时间戳。此工具不采集机械臂位姿。

## 连续采集

```sh
bazel run //cameras/g305:g305 -- --capture "$PWD/captures/session01" --count 10 --profile 848 530 30
```

只启动一次相机。多帧按 0、1、2 等子目录保存，单帧保持原目录结构。参数依次为宽、高、帧率，须同时受彩色流和深度流支持。同步写盘可能跳帧，count 表示保存数量。采集接口不保证返回机械臂停止后的首帧。

## C++ 接口

C++ 目标在 deps 添加 `//cameras/g305:driver`，仅使用帧和文件保存功能时添加 `//cameras/g305:camera`。独立部署自定义程序时可参考 g305 的运行库路径设置。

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
