# ArmGS

ArmGS 使用 Bazel 管理 C++20、Rust 和 AArch64 交叉编译。当前有三个独立命令行工具，分别用于生成视角、采集 RGB-D 和读取机械臂反馈。尚未实现自动联动、手眼标定或 3DGS 训练。

## 在开发机上构建

已验证的开发环境为 x86_64 Ubuntu 24.04、Bazel 9.3.3 和 GCC 13。使用仓库根目录的 .bazelversion 选择 Bazel。需要 Git、C++20 编译器、dpkg-deb，交叉编译另需 AArch64 GCC。Ubuntu 可执行：

```sh
sudo apt install build-essential git dpkg g++-aarch64-linux-gnu
bazel test //...
bazel build --config=release //...
bazel run //:armgs -- --preview
```

首次构建需联网获取 Bzlmod 依赖、Rust 工具链、PiPER 源码和设备 SDK。无需单独安装 Cargo。只生成视角可执行 `bazel build //:armgs`。调试时使用 `--config=debug`。

| 功能 | Bazel 目标 | 说明 |
| --- | --- | --- |
| 视角规划 | //:core、//:armgs | 输出 144 个角度，非机器人运动轨迹 |
| 相机 | //cameras/g305:camera、:driver、:g305 | [G305 独立编译和采集](cameras/g305/README.md) |
| 机械臂 | //robots/piper:driver、:piper | C++ 调用 Rust，单次读取位姿 |
| 部署 | //deploy:armgs、//deploy:g305 | 完整包或仅相机 |

## Jetson 部署

```sh
bazel build --config=jetson //deploy:armgs
```

将 bazel-bin/deploy/armgs-0.0.1-linux-aarch64.tar.gz 复制到目标机，解压到新目录：

```sh
mkdir armgs-0.0.1
tar -xzf armgs-0.0.1-linux-aarch64.tar.gz -C armgs-0.0.1
cd armgs-0.0.1
bin/armgs --preview > views.csv
bin/g305 --help
bin/piper --help
```

本机包使用 `bazel build --config=release //deploy:armgs`。bazel-bin 指向最近构建配置，切换配置前复制所需发布包。包中保留 bin、lib、shared 和许可文件的相对路径。

jetson 配置使用 /usr/bin/aarch64-linux-gnu-* 和对应的系统头文件、库，当前没有绑定特定 JetPack sysroot。armgs 静态链接，g305 和 piper 仍依赖目标机系统库。本次构建的 g305 引用了 GLIBCXX_3.4.32，piper 引用了 GLIBC_2.39。较旧系统应使用匹配目标机的工具链和 sysroot 重新构建。QEMU 启动测试无法验证设备、CAN、USB 或目标系统 ABI。

## Orbbec SDK

默认自动获取 Orbbec SDK 2.10.6，校验 SHA-256，随包提供运行库、扩展和许可。也可用以下参数指定已解包的目标架构 SDK 前缀，需包含 include/libobsensor 和 lib/libOrbbecSDK.so.2。

```sh
bazel build --repo_env=ARMGS_ORBBEC_AMD64=/absolute/sdk //deploy:g305
bazel build --config=jetson --repo_env=ARMGS_ORBBEC_ARM64=/absolute/sdk-arm //deploy:g305
```

目标机已安装 SDK 时，附加 `--config=system-sdk` 省略运行库打包。开发机仍需相应头文件和链接库，可以通过上述参数指定安装位置。

## PiPER 反馈

使用 [piper-sdk-rs](https://github.com/vivym/piper-sdk-rs/tree/d36b849) 的 SocketCAN 后端。程序只提供查询入口，连接过程由上游 SDK 处理，没有实现使能或运动命令。已配置好 CAN 接口且连接设备时可执行：

```sh
bazel run //robots/piper:piper -- --pose can0
```

成功时输出位置（米）、姿态（弧度）、CAN 和主机单调时钟时间戳（微秒）。反馈不完整或过期时返回非零状态。两种时间戳与相机时钟尚未对齐，不能直接作为同步数据集使用。

## 参与开发

阅读 [贡献指南](CONTRIBUTING.md)，在仓库根目录运行 `git config --local core.hooksPath .githooks` 启用提交检查。
