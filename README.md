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
