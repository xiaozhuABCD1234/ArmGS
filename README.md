# ArmGS

ArmGS 使用 Bazel 管理 C++20、Rust 和 AArch64 交叉编译。提供视角规划、RGB-D 采集、机械臂反馈、离线手眼标定和 3DGS 到位自动采集。支持 PiPER 环绕运动采集，尚未实现 3DGS 训练。另提供无实机可跑的 MuJoCo 仿真与 Web 上位机演示（见[下文](#mujoco-仿真与自动采集演示)）。2026-12-15 已在 dm-nx 以 10% 速度完成真机自动环绕拍摄：日志与命令行三次 24 视角采集，以及通过同一套 Web 上位机完成「点选目标 → 规划 → 开始执行 → 24 视角保存 → 回零」完整闭环（数据 `real_20261215_012743`，见[真机联调](#真机联调dm-nx2026-12-15)）。

## 目录结构

- `web/` 是调试上位机，复用 Lichtblick 源码并包含遥测桥接程序；`third_party/lichtblick` 为其只读子模块。
- `sim/` 是 C++20 MuJoCo 仿真后端、自动采集与数据集校验，并提供「仿真」上位机面板；见 [sim/README.md](sim/README.md) 与 [sim/docs/feasibility.md](sim/docs/feasibility.md)。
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
| 环绕扫描 | //:gs_orbit | [轨迹预览与执行](#环绕扫描) |
| 3DGS 采集 | //:gs_capture | [停稳后自动采集](#3dgs-自动采集) |
| 标定采集 | //:calibrate_capture | [G305 与 PiPER 配对采集](#标定采集) |
| 手眼标定 | //:hand_eye、//:calibrate | [离线点云标定](#离线手眼标定) |
| 部署 | //deploy:armgs、//deploy:g305 | 完整包或仅相机 |
| MuJoCo 仿真 | //sim:armgs_sim、//sim:validate_dataset | [MuJoCo 仿真与自动采集演示](#mujoco-仿真与自动采集演示) |

## Jetson 部署

```sh
npm --prefix web ci
npm --prefix web run build
bazel build --config=jetson //deploy:armgs
```

**发布包不包含前端编译过程。** `//web:dist` 和 `//web:bridge` 只收集已有的 `web/dist/`，所以改动上位机或桥接后必须先执行 `npm run build`。缺少 `dist/bridge.mjs` 时打包会直接报错，不会生成没有桥接的发布包；全新克隆后也要先构建前端，再执行 Jetson 打包。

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
bin/gs_capture --help
bin/gs_orbit --help
bin/gs_telemetry --help
```

解压后 `share/web/` 是上位机静态资源，`share/bridge.mjs` 是已打包好依赖的桥接脚本。目标机上用任意静态服务器把 `share/web/` 托管在**站点根**，例如：

```sh
printf ".js:application/javascript\n.wasm:application/wasm\n.css:text/css\n" > httpd.conf
busybox httpd -p 8080 -c "$PWD/httpd.conf" -h "$PWD/share/web"
```

然后浏览器打开 `http://设备地址:8080/`。桥接在另一个终端启动，只需要 Node.js 22，不需要安装 npm 依赖：

```sh
node share/bridge.mjs --calibration ~/captures/calib/handeye.json \
  --capture "$PWD/bin/gs_telemetry" --can can0 --host 0.0.0.0
```

在页面顶部填入 `ws://设备地址:8765` 后连接。桥接没有认证和加密，暴露到局域网时只能在可信网络使用。`file://` 直接打开无效，必须通过 HTTP 访问。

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

使用 [piper-sdk-rs](https://github.com/vivym/piper-sdk-rs/tree/d36b849) 的 SocketCAN 后端。只有 gs_orbit 的 --execute 模式发送运动指令，程序不切换使能状态。

读取必须走 SDK 的 driver 层。client 层在机械臂已使能或由示教按钮保持时会将连接判定为 maintenance，并在连接析构时发送 `disable_all`，一次性读取也会让机械臂失能下坠。只读工具和运动工具均使用 driver 层，退出时不发送失能命令。

已配置好 CAN 接口且连接设备时可执行：

```sh
bazel run //robots/piper:piper -- --pose can1
bazel run //robots/piper:piper -- --joints can1   # 20 Hz JSON 行，供桥接发布 /joint_states
```

`--pose` 输出一次位置（米）、姿态（弧度）、CAN 和主机单调时钟时间戳（微秒）；`--joints` 是持续输出 `{"joints":[...],"can_us":...,"host_us":...}` 的 JSON 行，只读反馈、不发控制帧。反馈不完整或过期时返回非零状态。两种时间戳与相机时钟尚未对齐，不能直接作为同步数据集使用。

**CAN 接口名**：本机 PiPER 走原生 mttcan 时是 `can0`；走 USB-CAN 适配器（`gs_usb`，如 dm-nx 当前实机）时是 `can1`、默认未启用，需要先：

```sh
sudo ip link set can1 up type can bitrate 1000000
ip -br link && candump -n 5 can1
```

下文示例里的 `can0` 可按 `ip -br link` 结果替换成实际接口。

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

## 鼠标点选扫描目标

使用自带的 [Web 上位机](web/README.md) 点选目标。上位机直接复用 Lichtblick 的 3D 渲染与消息管线源码，作为 `third_party/lichtblick` 子模块引入，不需要安装 Lichtblick 本体或扩展。开发机需要 Node.js 22。以下命令从仓库根目录执行。

```sh
git submodule update --init third_party/lichtblick
bazel build //:gs_telemetry //:gs_orbit
npm --prefix web ci
npm --prefix web run build
npm --prefix web start -- --calibration ../captures/calib/handeye.json --can can1 \
  --joints "$PWD/bazel-bin/robots/piper/piper" --urdf sim/model/piper.urdf
```

用静态服务器托管 `web/dist/`（开发时可用 `npm --prefix web run dev` 访问 `http://127.0.0.1:8090`），在顶部填入桥接地址 `ws://127.0.0.1:8765` 后连接。桥接默认只监听本机，远程使用见 [Web 调试说明](web/README.md)；也可加 `--host 0.0.0.0` 直接连 `ws://设备地址:8765`。保持机械臂和物体静止，首个有效点击冻结对应画面。可在启动参数中追加 `--record pick.mcap`，直接用上位机回放。

- **顶面 + 桌面估算中心**。先点物体顶面中心，再点同一水平支撑面上的空白处。取顶面点的基座 X、Y，Z 取两点高度平均值。适合直立且顶面中心位于物体中心正上方的物体。
- **直接使用表面点**。单击即以表面位置作为扫描目标。此时应核对场景中的物体包围球是否仍覆盖整个物体。
- 右键重新点选，Esc 取消。深度缺失或邻域深度不稳定时请换点。工具采用针孔模型和 5×5 邻域的有效深度中位数，使用腕部标定和实测末端位姿换算基座坐标。

确认窗口中的米制坐标后点击“下载 target.json”，将下载文件放在仓库根目录，停止桥接以释放相机。用 `--target` 替代 `--center`，两者互斥。更换标定、物体或基座位置后应重新点选。下面只预览轨迹。

```sh
bazel-bin/gs_orbit --calibration captures/calib/handeye.json \
  --target target.json --radius 0.25 --start -30 --sweep 60 \
  --elevation 25 --layer 40 --count 13 > orbit.csv
```

## 环绕扫描

`gs_orbit` 规划单层圆弧或多层半球轨迹，使用腕部手眼标定将相机目标换算为 PiPER 末端目标。下面的数值仅用于离线预览，不连接设备。

```sh
bazel build //:gs_orbit
bazel-bin/gs_orbit --calibration captures/calib/handeye.json \
  --center 0.35 0 0.10 --radius 0.25 --start -30 --sweep 60 \
  --elevation 25 --layer 40 --layer 55 --count 13 > orbit.csv
```

- `--center` 是物体中心在基座系中的 XYZ（米），也可使用上节的点选结果。`--radius` 是光心到物体中心的距离（米）。方位角从 +X 向 +Y 增加，仰角从水平面向上增加。`--roll` 可绕光轴旋转，默认 0。角度输入均为度。
- `--sweep` 可为负。圆弧包含两端，±360° 均匀取样且不重复起点。拍摄点至少相隔 3°。`capture=1` 表示拍摄点，其余为插值点。CSV 为末端位置（米）和 RPY（弧度）。检查退出码，遇到欧拉角跳变或接近万向锁时预览仍输出 CSV，但返回失败。可调整起始角、滚转角或分段。
- `--elevation` 给出首层，重复 `--layer` 添加仰角递增的层，范围为 0° 到小于 90°，层间至少 3°。每层拍摄 `--count` 张。上例共 39 张，相邻层反向扫描，沿同一方位角上升，过渡点不拍摄。

### 逆运动学与碰撞预检

不带 `--scene` 时仅预览几何路径。复制 [场景样例](examples/scene.json) 并按实测值修改，在预览命令中加入 `--scene scene.json`。程序对全程求逆解，检查关节限位和碰撞，通过后 CSV 增加六列关节角（弧度）。失败时报告首个失败点并退出，不会自动绕障。**执行模式必须提供场景文件。**

| 字段 | 含义 |
| --- | --- |
| seed_rad | 首个目标附近的六轴初值 J1–J6，弧度。数值逆解可能因初值不合适而失败 |
| table_z_m | 基座系中水平桌面的 Z，米。固定底座不检查桌面 |
| clearance_m | 各碰撞体之间额外保留的间距，米 |
| radii_m | 底座、大臂、小臂、腕部、末端到相机光心这五段的包络半径，米。样例值仅演示格式，需覆盖实际安装件 |
| object_radius_m | 以 `--center` 为中心包围扫描物体的球半径，米 |
| spheres_m | 额外障碍球列表，每项为基座系下的 [x, y, z, 半径]，米。没有时填 [] |

采用 [AgileX piper_sdk 0.6.2](https://pypi.org/project/piper-sdk/0.6.2/) 默认带偏移的改进 DH 参数和仓库所用 piper-sdk-rs 仿真 URDF 关节限位。阻尼最小二乘求解沿用上一点关节角。预检按末端直线和四元数插值，每 3 mm 或 0.01 rad 以内采样，并在关节空间加密至单轴步长不超过 0.01 rad。检查非相邻胶囊体自碰撞及环境碰撞。执行时读取关节反馈，检查实测碰撞和到位关节偏差（每轴 0.035 rad 以内）。

**实机低速采集已验证的范围与边界。** 2026-12-15 在 dm-nx 上以 10% 速度完成三次自动环绕拍摄（每次 24 视角、约 2 分钟）：前两次为命令行执行，第三次为浏览器里「表面点选 → 用于轨迹测试 → 自动规划 → 开始执行 → 回零」的完整闭环（见下节）。包括关节空间接近、笛卡尔接近、执行中 3D 机械臂随真实关节运动、回零到观察位，以及结束后相机恢复。已验证的只是这一台 PiPER、单个玩偶场景、44° 前方弧和有人值守的低速运行；位姿精度/重复性、真机上的暂停/继续/停止与手动摆位、异常与急停恢复、其他物体或更大范围均未验证。采样可能遗漏点间碰撞，胶囊体不包含未建模的线缆或夹具，MoveL 控制器实际选解及插值也可能有差异；新场景/新轨迹仍需独立核对。

- 实机执行需要已使能、已设定低速的 CAN MoveL 模式。加 `--setup-mode [PERCENT]` 可由程序请求 CAN 控制并设定速度百分比（默认 10）；不加时程序不改变速度。确保没有其他控制器同时发指令，并准备独立急停。
- 确认路径后将机械臂定位到首行位姿，使用相同参数并追加 `--execute --can can1 --output captures/orbit01`（按实际接口替换），去掉 CSV 重定向。执行时重新计算轨迹，不读取修改后的 CSV。起点容差 2 mm 和 0.015 rad。首帧保存成功后开始逐点移动，拍摄时记录实测位姿，输出格式同下节。
- 没有预先就位时加 `--goto-start`：程序从当前位姿分段直线移动到首点，每步不超过 1.5 cm 和 0.06 rad。首点靠近关节限位、直线接近不可行时改用 `--goto-start-joint`，先切 MoveJ 分步到首点，再切回 MoveL 并做一次到位修正。
- `--state [CAN]` 打印控制模式、机器人状态、运动状态和当前位姿、关节角，用于排查无法下发指令的原因；`--resume [CAN]` 清除急停或控制器故障，两者都不运动。
- 反馈过期、状态异常、单点超过 15 秒或 Ctrl-C 时停止下发后续目标。已发送的运动可能继续，程序退出不失能，Ctrl-C 不能替代急停。

## 真机联调（dm-nx，2026-12-15）

设备：Jetson Orin NX（aarch64），Orbbec Gemini 305 走 USB3；PiPER 通过 USB-CAN 适配器（`gs_usb`）接在 `can1`。

**已完成的实机验证**

- **相机与桥接**：`gs_telemetry --fps 15` 稳定采样，桥接预览约 2–3 fps 彩色/深度、约 1 Hz 点云；浏览器同时连接时 `gs_telemetry` 仍持续运行。必须让旧桥接/`gs_telemetry` 正常退出再重启，强杀会让相机残留在未关闭状态，下一次打开容易首帧超时。
- **点选与首轮规划**：上位机点小黄鸭顶面 + 桌面，得到基座中心 `(0.3699, 0.0013, 0.1204)` m 并下载 `target.json`（[real_target_pick.png](web/docs/images/real_target_pick.png)）。以观察位种子（[examples/scene_dm_nx.json](examples/scene_dm_nx.json)）通过 IK/碰撞预检，输出 74 航点。折叠位直接以当前关节为种子会报 `joint outside URDF limits`，因此首轮从观察位种子出发并加 `--goto-start-joint`。
- **首轮拍摄（`orbit_real01`）**：从折叠位 MoveJ 11 步到首点，10% 速度走 74 航点 / 24 视角，约 1 分 54 秒，`robot_status=0` 全程无故障，结束 `Saved 24 views`。数据在 `~/captures/orbit_real01`。这一轮暴露了取景问题：`top + table` 中心 `z=0.1204` m 是玩偶顶面与桌面的中点，而玩偶站在约 0.12 m 高的绿色支架上，中心落在支架顶，画面只拍到腿和支架，玩偶头部被裁掉（见下方对比图上半部分）。
- **重构图第二轮（`orbit_real02`，最终采用）**：把中心抬到 `z=0.17` m（玩偶中部）、包围球半径 `0.06` m，`radius 0.17`、仰角 `40/48/56°`、`8×3=24` 视角、`72` 航点；从 `orbit_real01` 末位用 `--goto-start` 笛卡尔接近（16 步、0.167 m / 0.92 rad）到新首点。没有用 `--goto-start-joint`：胶囊检查显示当前末位到新首点的关节空间插值会让腕部相机扫过玩偶（241 个采样中 120 个与包围球相交），而笛卡尔直线接近全程无碰撞且 IK 连续。执行约 1 分 53 秒，`Saved 24 views`，无故障；数据在 `~/captures/orbit_real02`，本地副本 `captures/orbit_real02`。24 帧均包含玩偶正脸、身体、腿和支架；头顶最上沿仍略被画幅裁掉（848×530、vFOV≈66°；再抬中心或加大半径的候选会被 IK/限位拒绝）。
- **3D 随动**：执行时停完整桥接、另起 `--no-camera` 关节桥接，3D 机械臂随真实关节运动（[real_3d_follow.png](web/docs/images/real_3d_follow.png)）。修复了 `--no-camera` 只声明 `/robot_description` 却不发送的问题：现在每秒向已连接观看者重发 URDF，3D 才能加载网格并随 `/joint_states` 运动；补了回归测试，web 测试 43/43。
- **结束后状态**：已重启完整桥接（相机+关节+URDF），相机/点云/3D 正常（[real_final.png](web/docs/images/real_final.png)）。机械臂仍使能、停在 `orbit_real02` 最后一个视角（仰角 56°、方位 202°），`robot_status=0`、无故障；没有自动回零命令，需人工/示教回位或另规划。
- **上位机完整闭环（`real_20261215_012743`，最终验证）**：玩偶被放回支架但位置已变后，在浏览器里用「表面点」点选玩偶，中心 `(0.4642, -0.0594, 0.1706)` m；点「用于轨迹测试」后按默认参数 `radius 0.16`、仰角 `42/50/58°`、`8×3=24` 视角、起始 158°、扫掠 44° 规划出 72 航点（无自动回退）。点「开始执行」后 72/72 航点、24/24 视角保存，约 1 分 45 秒；残差 0.15–0.50 mm / 0.02–0.15°，`transforms.json` 24 帧文件齐全，数据在 NX 的 `~/captures/real_20261215_012743`，本地副本 `captures/real_20261215_012743`；浏览器无 4xx/5xx 与控制台错误。随后点「回零」，`Home: direct` 直达观察位 `seed_rad`，模式回空闲。**首次尝试暴露并修复的问题**：关节空间接近时某步 J4 目标仅 0.0042 rad，实测停在 0.000（舵机死区），PiPER 的 `motion_status` 保持 1（未到达）；`gs_orbit` 把它当作“仍在运动”等待 20 秒后误报 `joint approach stalled`，机械臂停住且未碰撞。修复后按实测关节/位姿误差判断到位，并用“关节静止约 120 ms”区分未到达与仍在运动；`armgs_move_linear` 也接受已停稳的 `motion_status=1`。重部署后从停住的中间位姿直接再次「开始执行」即完成整条轨迹。**未逐项验证**：真机上的暂停/继续/停止与手动摆位本轮未单独点过（相关桥接逻辑已在 fake `gs_orbit` 单测和本地 UI 流程覆盖）；异常急停恢复、其他场景仍需现场验证。

![真机上位机：点选玩偶表面点后规划 24 视角 / 72 航点](web/docs/images/real_ui_plan.png)

![真机执行中 12/24：3D 随真实关节运动，轨迹点与进度同步更新](web/docs/images/real_ui_exec_mid.png)

![真机采集完成 24/24：数据集目录、缩略图与残差](web/docs/images/real_ui_done.png)

![真机回零到观察位：模式空闲、相机恢复实时](web/docs/images/real_ui_home.png)

![本次实拍单帧（视角 13）](web/docs/images/real_ui_view13.png)

![两轮取景对比：上为首轮 orbit_real01（头部被裁），下为重构图的 orbit_real02](web/docs/images/real_orbit_compare.png)

![重构图的单帧：玩偶正脸、身体、腿与支架](web/docs/images/real_orbit_view.png)

**最终采用的目标与场景**：`~/Projects/real_target2.json`（同 [examples/target_dm_nx_doll.json](examples/target_dm_nx_doll.json)，`center_m.z` 由 0.1204 调到 0.17，`note` 说明原因）与 `~/Projects/scene_real2.json`（同 [examples/scene_dm_nx_doll.json](examples/scene_dm_nx_doll.json)，`object_radius_m=0.06`，观察位种子）。首轮使用 `~/Projects/real_target.json` 与 `~/Projects/scene_dm_nx.json`（`object_radius_m=0.05`）。

**从上位机执行（与 MuJoCo 同一套 UI）**

真机桥接现在实现与 `armgs_sim` 相同的 REST + Foxglove WS 协议，「轨迹测试」面板无需区分后端：

1. 浏览器打开 `http://<设备地址>:8080/` 或 `http://<设备地址>:8765/`（桥接同时服务两个端口；WS 默认 8765）。
2. 「扫描目标」点选目标 → 点「用于轨迹测试（带入并规划）」；面板自动切到「轨迹测试」，按当前参数规划，3D 显示轨迹点（拍摄点绿色、过渡点琥珀色）。
3. 若请求的半径/仰角不可达，后端依次尝试若干半径/仰角组合，成功后把生效参数写回表单并在提示中说明；中心、张数、扫掠角不变。参数本身非法时直接报错。
4. 检查轨迹与现场后点「开始执行」；可暂停/继续/停止；结束后显示已拍缩略图、残差与数据集目录；「回零」回观察位（直连不安全时经收拢位）、「手动摆位」仅空闲可用。
5. 真机执行时 G305 由 `gs_orbit` 独占，桥接暂停 `gs_telemetry`：执行期间相机画面更新为最近保存的视角、点云暂停更新，3D 机械臂仍随关节与轨迹更新；结束后自动恢复实时相机与点云。暂停在下一个安全点生效。`--auto-start` 会检查当前关节/笛卡尔路径，不安全时会提示先回零。

**启动命令**（部署目录 `~/Projects/armgs-web`；桥接在 8765 提供 WS/REST/静态站点，并在 8080 再提供一份静态/API，沿用原地址；不再需要 busybox httpd）

```sh
cd ~/Projects/armgs-web
node share/bridge.mjs --calibration ~/captures/calib/handeye.json \
  --capture "$PWD/bin/gs_telemetry" --can can1 \
  --joints "$PWD/bin/piper" --urdf "$PWD/share/piper.urdf" \
  --mesh-base "http://<设备地址>:8765/model/agx_arm_urdf/" \
  --fps 4 --camera-fps 15 --host 0.0.0.0 --port 8765 \
  --scene "$PWD/share/scene_dm_nx_doll.json" \
  --plan-defaults "$PWD/share/plan_defaults_real.json" \
  --orbit "$PWD/bin/gs_orbit" --captures-dir /home/dev/captures --speed 10 \
  --web-dir "$PWD/share/web" --http-port 8080
```

URDF 里的 `package://agx_arm_description/agx_arm_urdf/` 由 `--mesh-base` 指向静态服务器，因此要把 `sim/model/agx_arm_urdf` 放到 `share/web/model/agx_arm_urdf`；桥接同时服务 `/model/*`。`share/bridge.mjs` 是 `npm run build` 的打包产物；设备上还需 `bin/gs_orbit`（带 `--auto-start`/`--home`/`--jog` 与暂停信号）、`bin/piper`（`--joints`）和 `bin/gs_telemetry`（`--fps`）。真机默认规划参数放在 `examples/plan_defaults_real.json`（部署到 `share/plan_defaults_real.json`），场景文件 `examples/scene_dm_nx_doll.json`（部署到 `share/scene_dm_nx_doll.json`）。

不改 UI 也可继续用 `--no-camera` 手动模式跑 `gs_orbit --execute`（见下），但它不再是上位机执行的必要条件。

**命令行执行（备用/脚本化；2026-12-15 已执行）**

1. 停掉完整桥接，确认 `gs_telemetry` 已退出，把相机释放给 `gs_orbit`；两者不能同时打开 G305。
2. 若希望执行时 3D 仍随关节运动，另起只发布关节/URDF 的桥接（`--no-camera`，不占相机）：

   ```sh
   node share/bridge.mjs --calibration ~/captures/calib/handeye.json --can can1 \
     --joints "$PWD/bin/piper" --no-camera --urdf "$PWD/share/piper.urdf" \
     --mesh-base "http://<设备地址>:8080/model/agx_arm_urdf/" --host 0.0.0.0
   ```

3. 首轮从折叠位执行（保留用于对比；`--setup-mode 10` 请求使能并切 CAN MoveL，`--goto-start-joint` 先走关节空间到首点，74 航点）：

   ```sh
   ./bin/gs_orbit --calibration ~/captures/calib/handeye.json \
     --target ~/Projects/real_target.json \
     --radius 0.16 --start 158 --sweep 44 --elevation 50 --layer 60 --layer 70 --count 8 \
     --scene ~/Projects/scene_dm_nx.json \
     --setup-mode 10 --goto-start-joint --execute --can can1 --output ~/captures/orbit_real01
   ```

4. 第二轮从首轮末位执行（最终数据；`--goto-start` 用笛卡尔直线接近到新首点，72 航点）：

   ```sh
   ./bin/gs_orbit --calibration ~/captures/calib/handeye.json \
     --target ~/Projects/real_target2.json \
     --radius 0.17 --start 158 --sweep 44 --elevation 40 --layer 48 --layer 56 --count 8 \
     --scene ~/Projects/scene_real2.json \
     --setup-mode 10 --goto-start --execute --can can1 --output ~/captures/orbit_real02
   ```

5. 完成后重启完整桥接查看最终姿态与相机；真机臂停在最后一个视角，需要人工/示教回位或再规划。

> 安全：`--setup-mode` 会真实使能机械臂，`--goto-start`/`--goto-start-joint` 会真实运动；先确认现场无人、急停在手边。本次两轮均在现场确认后以 10% 速度执行；同一时间只有 `gs_orbit --execute` 发送运动指令，另起的关节桥接只读 CAN 反馈。程序退出不失能，Ctrl-C 不能替代急停。

## 3DGS 自动采集

先完成腕部 G305 的手眼标定。将相机移到第一个视角，再启动采集。输出目录必须是新目录。

```sh
bazel build --config=release //:gs_capture
bazel-bin/gs_capture --can can0 --calibration captures/calib/handeye.json \
  --output captures/scene01 --count 60
```

程序只读 PiPER 反馈。通过示教或独立控制器移动机械臂，每到一个新视角保持静止，看到 `Saved` 再移动。首个稳定视角也计数。达到指定数量后退出，等待期间可按 Ctrl-C 结束采集，采集程序无法停止外部运动。

- 末端位姿采样在 0.5 秒内相对起点变化不超过 0.5 mm 和 0.002 rad 时触发。拍摄前后复核，检测到移动就重新等待。相机和机械臂没有硬件同步。
- 与任一已保存相机位姿同时相距不超过 1 cm、转角不超过 0.035 rad 时跳过。
- 每个视角在 `session_001/NNN/` 保存彩色 PPM、深度 PGM、相机参数和末端位姿。每次保存后更新根目录 `transforms.json`，包含相对彩色图路径、逐帧内参和 OpenGL 相机到机械臂基座的矩阵（米）。矩阵由末端位姿乘腕部标定，再翻转相机 Y、Z 轴得到。
- 使用针孔近似，未做畸变校正。训练端需支持逐帧内参和 PPM。只接受 COLMAP 数据的训练器需要另行转换。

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

## MuJoCo 仿真与自动采集演示

没有实机时，可以用 C++ MuJoCo 仿真测试机械臂轨迹规划，并跑通「点选目标 → 规划 → 关节运动 → 3D 显示 → 停稳拍摄 → 导出 → 自检」整条链路：官方 PiPER + AGX 夹爪模型、腕部相机、自动环绕采集、`transforms.json` 导出、数据集自检，以及复用 Lichtblick 的上位机（「扫描目标」+「轨迹测试」面板）。详细架构、命令与限制见 [sim/README.md](sim/README.md)，可行性、开源组件与许可证、覆盖限制见 [sim/docs/feasibility.md](sim/docs/feasibility.md)。

```sh
# 仿真依赖 web/dist；首次或改动前端后先构建
npm --prefix web ci
npm --prefix web run build

# 本机默认 Bazel 输出根不可写，统一指定 --output_user_root；可写环境可省略
bazel --output_user_root=/tmp/bazel-armgs build //sim:armgs_sim //sim:validate_dataset

# 无界面自动采集（约 18 秒），产物在 datasets/sim_<UTC 时间戳>/
./bazel-bin/sim/armgs_sim --auto --out datasets
./bazel-bin/sim/validate_dataset datasets/sim_YYYYMMDD_HHMMSS

# 单端口启动静态上位机 + REST + Foxglove WebSocket
./bazel-bin/sim/armgs_sim --serve --port 8765 --web-dir web/dist
# 浏览器打开 http://127.0.0.1:8765/
```

- 上位机流程：默认进入「扫描目标」，在仿真相机上点选「顶面+桌面」→ 点「用于轨迹测试（带入并规划）」自动切到「轨迹测试」并规划 → 3D 面板同步显示轨迹与 URDF 关节运动（点「开始执行」后机械臂实际按轨迹运动、当前关节角实时刷新）。也可在「轨迹测试」里手填中心、调半径/仰角/扫掠角、暂停/继续/停止/回零/复位/点动。
- 默认自动采集 **24 视角 / 74 航点**：方位 158°–202°、3 层仰角 50°/60°/70°；数据集自检通过（最大重投影偏离 3.37 px、跟踪残差 0.999 mm / 0.003 rad；UI 点选+执行流程采集 `datasets/sim_20261214_154618`，通过：最大 3.66 px / 1.075 mm · 0.003 rad；同一 `target.json` 交给 `gs_orbit --target --scene` 也通过 IK/碰撞预检，详见 feasibility 4.8）。
- **覆盖限制**：受真实手眼安装与 J5 腕部限位（±1.22 rad）限制，当前只覆盖约 44° 方位弧，不覆盖全周/背面；首期按可达弧尽力采集。若要全周，需转台、改相机支架安装角或调整目标/臂位并重新标定。
- 单端口同时托管 `web/dist`、`/api/*`、`/model/*` 与 Foxglove WS（`/robot_description`、`/joint_states`、`/armgs/color|depth|intrinsics|pick|points|plan|tf`）；接口见 [sim/docs/api.md](sim/docs/api.md)。
- 仿真只验证软件链路与格式自洽，**不证明真机精度或 3DGS 画质**；3DGS 训练与 Nerfstudio 实际解析本次未运行。
- 本机实测自动采集 `datasets/sim_20261214_154528`、UI 点选+执行流程 `datasets/sim_20261214_154618`（`datasets/` 已忽略）；截图见 [sim/docs/images/](sim/docs/images/)。

## 参与开发

阅读 [贡献指南](CONTRIBUTING.md)，在仓库根目录运行 `git config --local core.hooksPath .githooks` 启用提交检查。
