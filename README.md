# ArmGS

机械臂多视角采集项目。当前提供 C++20 构建框架和离线视角示例。示例仅输出角度，未计算机器人运动轨迹，未接入设备或 3DGS 训练。

## 快速开始

Linux 需要 CMake 3.21+、Ninja、支持 C++20 的编译器。Ubuntu 可安装 `sudo apt install build-essential cmake ninja-build`。当前构建无需联网下载库。

```sh
cmake --preset release
cmake --build --preset release
ctest --preset release
./build/release/armgs --preview > build/views.csv
cmake --build --preset release --target package
```

CSV 含方位角和仰角（度），每层 36 个视角，共 4 层。摘要写入标准错误。

## 部署

将 build/release/ArmGS-*.tar.gz 中对应的包复制到架构、glibc 与 libstdc++ 版本兼容的 Linux 机器。以本次 x86_64 构建为例：

```sh
tar -xzf ArmGS-0.0.1-Linux-x86_64.tar.gz
./ArmGS-0.0.1-Linux-x86_64/bin/armgs --help
```

本机也可在构建后运行 `cmake --install build/release --prefix "$HOME/.local"` 安装到用户目录。切换架构时请在目标平台重新构建。

## 开发

- include/armgs 和 src 组成核心静态库 ArmGS::core。新增实现文件需列入 CMakeLists.txt 的 armgs_core 源文件列表。
- apps/main.cpp 处理命令行。设备 SDK 可按需添加独立目标，避免离线测试依赖硬件。
- tests 存放核心测试，命令行测试由 CTest 直接运行。
- IDE 可选 debug 或 release 预设。编译数据库位于 build/<预设>/compile_commands.json。

手动分步构建：

```sh
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
```

## 参与开发

首次克隆后在仓库根目录执行 `git config --local core.hooksPath .githooks` 启用提交检查。分支、提交和评审流程见 [贡献指南](CONTRIBUTING.md)。

## Jetson 交叉编译

在 x86_64 Ubuntu 开发机安装交叉编译器（本机已安装可跳过），然后在项目根目录执行：

```sh
sudo apt install g++-aarch64-linux-gnu
cmake --preset jetson
cmake --build --preset jetson --target package
```

将 build/jetson/ArmGS-0.0.1-Linux-aarch64.tar.gz 复制到运行 64 位 ARM Linux 的 Jetson，在设备上执行：

```sh
tar -xzf ArmGS-0.0.1-Linux-aarch64.tar.gz
./ArmGS-0.0.1-Linux-aarch64/bin/armgs --preview > views.csv
```

当前 CPU 示例默认静态链接，部署时无需另装 C++ 运行库。静态链接只用于 armgs 示例及其测试。g305 动态链接，部署前需核对目标系统运行库。

发布预设关闭测试。开发机安装 qemu-user-static 后可在独立目录模拟运行 ARM 测试：

```sh
cmake --preset jetson -B build/jetson-test -DBUILD_TESTING=ON -DCMAKE_CROSSCOMPILING_EMULATOR=/usr/bin/qemu-aarch64-static
cmake --build build/jetson-test
ctest --test-dir build/jetson-test --output-on-failure
```

## 可选相机模块

[Gemini 305 驱动与采集工具](cameras/g305/README.md) 独立配置、编译和部署。主工程默认不下载相机 SDK。

在根目录构建含相机工具的完整发布包：

```sh
cmake --preset release-g305
cmake --build --preset release-g305 --target package
ctest --preset release-g305

cmake --preset jetson-g305
cmake --build --preset jetson-g305 --target package
```

两个预设开启 ARMGS_WITH_G305，分别输出到 build/release-g305 和 build/jetson-g305。包内 bin/armgs 用于视角规划，bin/g305 用于采集。设备接口、帧保存和驱动分别位于 cameras/g305/include、src/frame.cpp 和 src/g305.cpp。
