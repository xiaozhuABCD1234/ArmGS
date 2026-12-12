# ArmGS

ArmGS 使用 Bazel 管理 C++20、Rust 和 AArch64 交叉编译。提供视角规划、RGB-D 采集、机械臂反馈和离线手眼标定。尚未实现机械臂自动运动或 3DGS 训练。

## 目录结构

- `apps/` 只放命令行程序入口，负责解析参数、调用库和输出结果。
- `src/` 放视角规划、手眼标定、标定文件读写和采集会话的实现，对应头文件放在 `include/armgs/`。
- `cameras/` 和 `robots/` 分别放相机和机械臂驱动。
- `tests/` 放主程序和库的测试。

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
| 标定采集 | //:calibrate_capture | [G305 与 PiPER 配对采集](#标定采集) |
| 手眼标定 | //:hand_eye、//:calibrate | [离线点云标定](#离线手眼标定) |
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
bin/calibrate --help
bin/calibrate_capture --help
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

使用 [piper-sdk-rs](https://github.com/vivym/piper-sdk-rs/tree/d36b849) 的 SocketCAN 后端。程序只提供查询入口，连接过程由上游 SDK 处理，没有实现使能或运动命令。

读取必须走 SDK 的 driver 层。client 层在机械臂已使能或由示教按钮保持时会将连接判定为 maintenance，并在连接析构时发送 `disable_all`，一次性读取也会让机械臂失能下坠。当前实现只读反馈帧，进程退出不发送任何控制帧。

已配置好 CAN 接口且连接设备时可执行：

```sh
bazel run //robots/piper:piper -- --pose can0
```

成功时输出位置（米）、姿态（弧度）、CAN 和主机单调时钟时间戳（微秒）。反馈不完整或过期时返回非零状态。两种时间戳与相机时钟尚未对齐，不能直接作为同步数据集使用。

## 拍摄 3DGS 数据集

先按下节完成腕部手眼标定，保持相机安装位置不变。每个静态场景使用独立的原始目录，不要混入标定帧。

```sh
bazel build --config=release //:calibrate_capture
bazel-bin/calibrate_capture --output captures/statue --3dgs datasets/statue --handeye captures/calib/handeye.json
```

手动从不同高度绕物体换位，保持相邻画面重叠。停稳后按空格拍一帧，看到 `Saved` 再移动。`D` 归档上一帧，`N` 在同一场景新开一批，`Q` 导出所有未归档帧并退出。中断后可用同一原始目录续拍。导出目标必须是新目录；只想重新导出时无需连接设备：

```sh
bazel-bin/calibrate_capture --output captures/statue --3dgs datasets/statue-v2 --export-only
```

默认标定文件为 `captures/calib/handeye.json`。导出采用 Nerfstudio 格式：`images/*.ppm` 为无损 RGB，`transforms.json` 包含逐帧针孔内参和相机到机械臂基座的位姿（米，OpenGL 相机轴）。不做畸变校正，深度和时间戳保留在原始目录。未生成 COLMAP 稀疏模型或初始点云。

## 标定采集

适用于固定在 PiPER 末端的 G305。连接一台相机并配置好 CAN 接口后，从仓库根目录启动。部署包中使用 `bin/calibrate_capture`。设备在按空格时才会打开。

```sh
bazel build --config=release //:calibrate_capture
bazel-bin/calibrate_capture --can can0 --output captures/calib
```

手动换位并等机械臂停稳后按空格，看到 `Saved` 再换位。程序只读取位姿，不发送运动指令。建议先采集 9～15 个多轴旋转且相邻画面有充分重叠的视角。终端快捷键无需回车。

```text
captures/calib/
├── session_001/
│   ├── 001/
│   ├── ...
│   └── 009/
├── session_002/
│   ├── 010/
│   └── ...
└── handeye.json
```

每个 `session_NNN/` 是一批采集，视角目录沿用全库连续编号，不按批次重新计数，因此目录名本身就是采集顺序。换场景或重新拍摄时按 N 开新批次，旧批次保留不动。提示首行的 `2 sessions` 表示已有两批，当前批次名显示在行尾。

| 按键 | 操作 |
| --- | --- |
| 空格 | 读取 PiPER 位姿，启动 G305 并丢弃首帧，采集 RGB-D，再读一次位姿 |
| N | 在当前根目录下新建 `session_NNN/` 并切换过去；当前批次还没有视角时重复按不会多建目录 |
| D | 将编号最大的视角移至它所属批次内的 `.undo-XXXXXX/`，可手动移回未占用的编号 |
| C | 用当前全部数字目录做眼在手上标定，成功后覆盖根目录的 `handeye.json` |
| Q | 退出，重新打开同一目录可继续采集 |

拍摄前后平移变化超过 0.5 mm 或旋转变化超过 0.002 rad 时拒绝本次采集。两次读数只能检查端点差异，无法检测中途运动后回到原位，也不提供硬件同步。通过后保存第二次位姿。每组包含 `color.ppm`、`depth.pgm`、`camera.csv` 和 `pose.csv`，全部写完才发布为 `001`、`002` 等目录。若已有视角缺文件、有空文件或编号出现断档，启动时会报告路径，请先移走不完整的组。增加或撤销视角后要重新按 C 更新矩阵，失败时保留上次结果。旧版本直接放在根目录的视角目录不再接受，启动会提示移入 `session_001/`。

默认使用 `can0` 和当前工作目录下的 `captures/calib`。可加 `--once` 采一组后退出；用 `--initial x,y,z,rx,ry,rz` 指定标定初值（米、弧度），用 `--trim`、`--max-distance` 调整匹配比例与最远距离。离线测试执行 `bazel test //tests:capture_test //tests:commands_test`。

## 离线手眼标定

参考 [RegHEC 移植项目](https://github.com/payam-nourizadeh/eye_hand_calib_pointcloud) 的共享外参配准模型，使用 Eigen 和 nanoflann 实现。对相邻视角逐对保留最近的匹配点，用带阻尼的 Gauss–Newton、一步 Anderson 加速和回溯优化同一个外参。只做局部精化，未实现贝叶斯全局搜索。建议从机械安装尺寸估算初值。

```sh
bazel build --config=release //:calibrate
# 在同一静止位姿下采集一组，换位后依次保存到 002、003 等目录
bazel run //cameras/g305:g305 -- --capture "$PWD/captures/calib/session_001/001"
bazel run //robots/piper:piper -- --pose can0 > captures/calib/session_001/001/pose.csv
# 采集完成后执行。下列初值仅演示格式，需按安装姿态替换
bazel-bin/calibrate captures/calib wrist 0.05,0,0.03,0,0,0 > captures/calib/handeye.json
```

使用 `calibrate DIR wrist|fixed [x,y,z,rx,ry,rz [trim [max_distance_m]]]`。初值平移以米计，角度以弧度计，旋转按 Rz Ry Rx 组合。默认单位矩阵、每对保留 90% 匹配、最远保留距离 0.1 米。建议使用 release 构建。程序读取完整点云，处理高分辨率深度帧可能耗时。另可用 `calibrate --verify FILE` 校验已有标定文件。

- **wrist** 适用于相机固连末端、场景静止。输出相机到末端的变换。基座下的相机位姿为 `T_base_ee * T_ee_camera`。
- **fixed** 适用于外置相机、目标固连末端。输出相机到基座的变换。应先删除静止背景，可把无关深度置零。
- 至少采集三个视角，建议从 9 个开始。绕多个非平行轴转动，相邻视角应有足够重叠。每帧使用末端到基座的位姿。确认设备欧拉角约定及末端参考点，采集期间保持静止，程序不进行时间同步。
- 默认按 `session_NNN/` 批次顺序、批次内按数字子目录顺序读取 G305 的 `depth.pgm`、`camera.csv` 和同目录 PiPER 的 `pose.csv`。没有批次目录时兼容旧版扁平数字目录。按对齐后的彩色内参反投影，输出对应彩色相机坐标系。跳过零深度，无额外畸变校正。
- 若 DIR 内有 `RobotPoses.dat`，则读取从 1 连续编号的 `view1d.pcd` 或 `view1.pcd` 等文件。点坐标为米，支持 float32 XYZ 的 ASCII 或小端 binary，以及参考示例带 4 字节尾部填充的 binary。每行位姿为 `rx,ry,rz,tx,ty,tz`，角度为弧度，平移为毫米，支持逗号或空白分隔。
- 成功后标准输出为 `armgs.handeye/1` JSON 文档，标准错误输出保留点的 RMSE、匹配数、正规矩阵条件数与迭代次数。失败返回非零，最多迭代 100 次。配准残差不能代替外参误差，使用独立位姿验证后再接入重建。

### 标定文件

`handeye.json` 把矩阵和它的含义放在一起，单独拷贝或手工改数值都不会丢掉语义。标定采集按 C 时先写临时文件再原子替换，失败保留上一份结果；用 `calibrate > handeye.json` 时由 shell 截断目标文件。旧版本的 `handeye_matrix.csv` 不再被读取，也不会自动迁移；升级后请重新标定一次生成 `handeye.json`。

```json
{
  "schema": "armgs.handeye/1",
  "created_utc": "2026-12-12T15:40:48Z",
  "mount": "wrist",
  "parent_frame": "ee",
  "child_frame": "camera",
  "units": "m",
  "row_major": true,
  "matrix": [[1.0, 0.0, 0.0, 0.05], [0.0, 1.0, 0.0, 0.0],
             [0.0, 0.0, 1.0, 0.03], [0.0, 0.0, 0.0, 1.0]],
  "stats": {"views": 9, "matches": 18422, "iterations": 12, "rmse_m": 0.0012, "condition": 42.5},
  "input": {"root": "captures/calib", "sessions": ["session_001", "session_002"]},
  "tool": {"name": "armgs", "version": "0.0.1"}
}
```

上例的矩阵为便于阅读做了压缩。实际文件按两空格缩进、矩阵逐元素换行，diff 时能看清是哪个元素变了。

- `mount` 和 `parent_frame` 共同确定矩阵方向：`wrist` 表示 `T_ee_camera`，父坐标系为 `ee`；`fixed` 表示 `T_base_camera`，父坐标系为 `base`。子坐标系固定为 `camera`。读取时会校验两者一致，并检查旋转块正交、最后一行是 `0,0,0,1`；不一致或未知 `schema` 直接报错。
- `matrix` 为行主序 4×4，平移以米计。左乘相机坐标得到父坐标系坐标，因此 `wrist` 下基座位姿为 `T_base_ee * matrix`。
- `stats` 记录标定时的视角数、匹配数、迭代次数、RMSE 和条件数，`input` 记录来源目录与批次。增删视角后这些值会变化，可用于判断矩阵是否过期。
- `calibrate --verify FILE` 读取并校验文件，成功时打印挂载方式、视角数与残差，失败返回非零。
- `captures/` 不纳入版本库。需要留档或给重建流程使用时，把 `handeye.json` 复制到受版本管理的目录，或直接以文件路径作为参数传入。

C++ 接口见 [hand_eye.hpp](include/armgs/hand_eye.hpp)，标定文件读写见 [calibration_io.hpp](include/armgs/calibration_io.hpp)。使用 `bazel test //tests:hand_eye_test //tests:calibrate_test` 进行离线回归测试。

## 参与开发

阅读 [贡献指南](CONTRIBUTING.md)，在仓库根目录运行 `git config --local core.hooksPath .githooks` 启用提交检查。
