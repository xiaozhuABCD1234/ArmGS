# ArmGS MuJoCo 仿真与 Web 上位机

`sim/` 用 C++20 + [MuJoCo](https://mujoco.org/) 搭了一个桌面级 PiPER 机械臂仿真：腕部相机按环绕轨迹自动拍摄，导出带相机位姿的 3DGS 数据集，并通过单端口的 REST + Foxglove WebSocket 驱动现有 Lichtblick 上位机（「仿真」面板）。

**定位**：在没有实机的情况下跑通「场景 → 规划 → 运动 → 停稳拍摄 → 位姿导出 → 校验 → 上位机显示」整条软件链路，并作为后续误差注入与覆盖评估的试验台。**仿真不能证明真机精度或 3DGS 画质**；3DGS 训练与 Nerfstudio 实际解析本次均未运行（见[已知限制](#已知限制与后续路线)）。

可行性分析、覆盖限制与分阶段计划见 [docs/feasibility.md](docs/feasibility.md)，REST/WS 契约见 [docs/api.md](docs/api.md)。

## 快速开始

从仓库根目录执行。首次需先构建前端（`web/dist` 已忽略，必须本地生成）：

```sh
npm --prefix web ci
npm --prefix web run build

# 本机默认 Bazel 输出根不可写，统一指定 --output_user_root；若你的环境可写可省略
bazel --output_user_root=/tmp/bazel-armgs build //sim:armgs_sim //sim:validate_dataset

# 无界面自动采集（约 17 秒），产物在 datasets/sim_<UTC 时间戳>/
./bazel-bin/sim/armgs_sim --auto --out datasets
./bazel-bin/sim/validate_dataset datasets/sim_YYYYMMDD_HHMMSS

# 启动 Web 上位机 + REST + Foxglove WS（同一端口）
./bazel-bin/sim/armgs_sim --serve --port 8765 --web-dir web/dist
# 浏览器打开 http://127.0.0.1:8765/
```

打开页面后默认激活「仿真」面板并自动显示机械臂；点击「规划」可离线验证轨迹，点击「开始」会先移动到首视角再自动采集。页面由开发服务器 `npm --prefix web run dev`（8090 端口）托管时，仿真面板会按 `?api=`、`?connect=` 或 `http://<hostname>:8765` 推导后端地址，可直接在顶部连接 `ws://127.0.0.1:8765`。

停止服务：`pkill -x armgs_sim`。服务无认证、无加密，`--host 0.0.0.0` 只应在可信网络使用。

## 实测结果（2026-12-14）

- 默认参数自动采集：**24 视角 / 76 航点**，总耗时 **17.45 s**（wall 18.8 s；多次实测 14–18 s）；数据集 `datasets/sim_20261214_151019`（`datasets/` 已忽略，不随仓库提交）。
- 覆盖：方位 **158°–202°（44°）**，8 个方位 × 3 层仰角（45°/57°/69°），对象为桌面小黄鸭（目标中心 `(0.32, 0, 0.10)`，半径 0.16 m）。
- `validate_dataset` 通过：最大目标重投影偏离光轴 **3.31 px**（平均 2.61 px），光轴指向误差最大 **0.463°**，跟踪残差最大 **0.979 mm / 0.0033 rad**，位姿刚体误差 **3.529e-15**。
- Web 面板点击流程（规划 → 开始 → 暂停 → 继续 → 完成）实测通过，采集数据集 `datasets/sim_20261214_151054`（含暂停/继续；校验通过：最大 3.53 px / 平均 2.77 px / 0.493° / 1.009 mm · 0.0035 rad / 3.285e-15）；截图取自该次运行。REST 启停/暂停/继续/停止、回零、复位、点动与非法参数也均已实测，见 [docs/feasibility.md](docs/feasibility.md) 第 7 节。
- 覆盖限制已实测确认：使用真实 `work/handeye.json` 安装方式与现有 J5 腕部限位（±1.22 rad）时，连续可达弧就是约 44°，更宽的弧（例如 40° 起 220°）会因 IK/分支跳变被规划器干净拒绝。**用户已明确首期不要求 3DGS 全周覆盖，按可达弧尽力采集即可**；全周方案留作后续选项（转台、改相机安装角、调整目标/臂位）。

![上位机界面](docs/images/ui.png)

![已拍视角缩略图](docs/images/ui_views.png)

![场景与机械臂](docs/images/scene_overview.png)

![采集视角拼图](docs/images/capture_montage.jpg)

## 架构

```text
sim/src/main.cpp
  ├─ --auto   → Simulator → datasets/sim_<UTC>/（图像/深度/位姿/transforms.json/manifest.json）
  └─ --serve  → run_server(Simulator)   单端口 8765
                  ├─ GET /              web/dist 静态上位机
                  ├─ GET /model/*       PiPER/夹爪 DAE、STL、合并 URDF
                  ├─ GET/POST /api/*    仿真控制 REST（供「仿真」面板）
                  └─ Foxglove WebSocket /robot_description、/joint_states、
                                        /armgs/color|intrinsics|points|plan|tf

Simulator：MuJoCo 物理步进 + PD/重力补偿 → 状态机（approach/follow/settle/capture）
           → Viewer（EGL 离屏渲染）→ 采集线程落盘；引擎线程约 4 ms 一跳
           → Server 线程渲染/广播，100 ms 发布一次 Foxglove 话题
```

关键行为：

- **规划**：`planner.cpp` 移植自仓库现有 `src/kinematics.cpp` 与 `src/orbit.cpp`（同一套 DH、关节限位、胶囊碰撞与环绕几何），并增加锚点播种 + 连续分支跟踪，避免相邻采样在 IK 分支间跳变（跳变阈值 0.5 rad）。
- **运动**：`sim/config/scene.json` 的 `seed_rad` 是首视角锚点；MuJoCo 关节带 armature/damping，电机力矩由 PD + 重力补偿计算，按关节空间插值逐段运动。
- **拍摄**：到达拍摄点后进入 0.35 s 稳定窗口（`settle_seconds`），再渲染、记录 MuJoCo 实际位姿并落盘；规划器 FK 与仿真实际位姿的差记入 `residual_m` / `residual_rad`，目标重投影记入 `aim_error_px`。
- **腕部相机**：mocap body，内参由 848×530 与 fovy=65.82° 得到：`fx=fy=409.47, cx=424, cy=265`，无畸变；手眼矩阵复用仓库真实标定 `work/handeye.json`（复制到 `sim/config/handeye.json`，19 视角，配准 RMSE 5.27 mm，仅作安装外参使用）。
- **线程**：EGL 上下文按渲染线程绑定；`/api/state` 与 Foxglove 广播读取不可变快照；采集文件写完再原子替换 `transforms.json` / `manifest.json` / `poses.csv`。

### 文件结构

| 路径 | 说明 |
| --- | --- |
| `sim/BUILD.bazel` | 目标：`planner`、`viewer`、`simulator`、`server`、`armgs_sim`、`validate_dataset`、`planner_test` |
| `sim/src/main.cpp` | CLI：`--auto` / `--serve` 及参数 |
| `sim/src/planner.cpp` | FK/IK、环绕位姿、碰撞、规划与分支跟踪 |
| `sim/src/simulator.cpp` | 仿真状态机、采集与导出、REST 状态 JSON |
| `sim/src/viewer.cpp` | EGL 离屏渲染、PNG/JPEG/深度 PGM 编码 |
| `sim/src/server.cpp`、`schemas.cpp` | Boost.Beast HTTP/WS、静态站点、Foxglove 协议与内嵌 schema |
| `sim/src/validate.cpp` | 数据集自检器 `validate_dataset [--json] DIR` |
| `sim/include/armgs/sim/` | 对外头文件 |
| `sim/config/` | 场景/手眼配置 |
| `sim/model/` | `scene.xml`、合并后的 `piper.urdf`、官方 URDF/网格、CC0 场景资产 |
| `sim/tests/planner_test.cpp` | 规划器回归：FK 参考值、IK 回代、默认 24 视角/76 航点、光轴/半径、非法参数与不可达大弧 |
| `sim/docs/` | 可行性分析、REST/WS 契约、截图 |
| `web/src/panels/sim/` | 现有 Lichtblick 上位机中的「仿真」面板 |

## 命令与参数

```text
armgs_sim --auto  [--out datasets] [--model sim/model/scene.xml] [--handeye FILE] [--scene FILE]
armgs_sim --serve [--port 8765] [--host 127.0.0.1] [--web-dir web/dist] [--model ...] [--handeye ...] [--scene ...]
armgs_sim --help
validate_dataset [--json] DATASET_DIR
```

`--auto` 创建新的 `sim_<UTC时间戳>` 目录，完成后退出并打印 `plan valid/views/waypoints`、耗时与数据集路径；不删除历史数据集。`--serve` 启动后先自动规划默认参数，并停在 idle，等待面板/接口命令。相对路径均以仓库根目录为基准，请在仓库根目录运行。

默认规划参数（`sim/include/armgs/sim/planner.hpp` 与 `sim/config/scene.json`）：`center=(0.32, 0, 0.10)`、`radius=0.16`、`elevations=[45, 57, 69]`、`count=8`、`start=158`、`sweep=44`、`roll=0`。

## 数据集格式

```text
datasets/sim_YYYYMMDD_HHMMSS/
├── images/000.png ... 023.png     # 848×530 RGB PNG（无损）
├── depth/000.pgm  ... 023.pgm     # 16-bit 大端 PGM，单位毫米，0 表示无效
├── previews/000.jpg ... 023.jpg   # 848×530 JPEG（面板缩略图）
├── views/000.json ... 023.json    # 实际末端/相机构型、关节角、残差、稳定耗时
├── transforms.json                # Nerfstudio 风格：camera_model=OPENCV + 24 帧
├── manifest.json                  # 仿真/模型/手眼/目标/规划参数/约定/逐帧元数据
└── poses.csv                      # 23 列：末端/相机/关节/残差/aim_error_px
```

- `transforms.json`：`frames[]` 含 `file_path`、`transform_matrix`（**相机到基座**，OpenGL 相机轴 +X 右、+Y 上、-Z 向前，米）、`w/h/fl_x/fl_y/cx/cy`；世界系为基座系、桌面顶面 z=0。
- 与真机导出的差异：真机图像为 PPM、无深度位姿元数据；仿真为 PNG + 深度 + manifest/poses.csv。两者 `transforms.json` 字段一致。深度未写入 `transforms.json`。
- `validate_dataset` 检查：PNG 格式与尺寸、内参/位姿一致性、旋转块正交与行列式、变换末行、`manifest` 与 `transforms` 对齐、`poses.csv` 行数/列数、目标重投影、光轴指向、跟踪残差、覆盖集合。**尚未检查**相邻视角重叠率、物体表面覆盖率、深度有效率与真实图像质量（这些列入 P1/后续）。
- 数据集目录被 `.gitignore` 忽略；需要留档时自行复制或上传制品库。

## REST 与 Foxglove 话题

完整字段与示例见 [docs/api.md](docs/api.md)。要点：

- `GET /api/state` 返回仿真模式、关节/末端/相机位姿、规划参数与视角、已拍视角、残差与数据集路径。
- `POST /api/command`：`plan`（离线规划）、`start`、`pause`、`resume`、`stop`、`home`、`reset`、`jog`。`plan.valid=false` 时 `error` 给出中文原因。
- 其它：`/api/camera.jpg`、`/api/views/<n>.jpg`、`/api/dataset/transforms.json`、`/api/health`。
- Foxglove 话题：`/robot_description`（URDF，网格 URL 按 Host 改写为 `http://<host>/model/...`）、`/joint_states`、`/armgs/color`、`/armgs/intrinsics`、`/armgs/points`（当前视角深度点云，每 2 像素抽稀，0.05–3 m）、`/armgs/plan`（拍摄点绿色/路径点琥珀色）、`/armgs/tf`。

## Web 上位机集成

复用现有 Lichtblick 源码构建的上位机，不新增前端依赖：

- `web/src/panels/sim/`：`SimPanel.tsx` + `useSimState.ts` + `api.ts`（纯函数与 REST/轮询封装）+ `simStyles.ts`；提供规划参数表单、规划/开始/暂停/继续/停止/回零/复位/点动、实时相机、已拍视角缩略图与残差。
- `web/src/app/state.ts`：`PanelId` 增加 `sim`（`STATE_VERSION=3`）；默认 3D 面板订阅 `/armgs/plan` 与 `/robot_description`，隐藏 URDF/TF 坐标轴，使用 headlight 与近距离取景；旧配置迁移时自动补上「仿真」面板。
- `web/src/app/Workspace.tsx`：注册 `SimPanelAdapter`，并修复右侧分栏 `minmax(0,1fr)` 溢出。
- 原有真机桥接、3D/图像/扫描目标面板保持不变；同一页面既可连真机桥接，也可连仿真服务。

## 模型与开源组件

| 组件 | 用途 | 分发/获取方式 | 许可证 |
| --- | --- | --- | --- |
| [MuJoCo](https://github.com/google-deepmind/mujoco) 4.1.0 | 物理仿真与离屏渲染 | Bzlmod `http_archive` 下载 x86_64 包，不入库；`third_party/mujoco/` 仅构建适配 | Apache-2.0 |
| [agx_arm_urdf](https://github.com/agilexrobotics/agx_arm_urdf) | PiPER + AGX 夹爪模型/网格 | 已复制到 `sim/model/agx_arm_urdf/`，保留 `LICENSE`（MIT） | MIT |
| [Poly Haven](https://polyhaven.com/) `rubber_duck_toy`、`wood_table_001` | 桌面小黄鸭与木纹 | 已转换/复制到 `sim/model/object/`，见 [object/README.md](model/object/README.md) | CC0 |
| [Lichtblick](https://github.com/lichtblick-suite/lichtblick) | 3D/图像/消息管线 | 子模块 `third_party/lichtblick`（`v1.32.0`） | MPL-2.0 |
| Boost.Beast / Boost.Asio | HTTP + WebSocket 服务端 | Bazel 依赖 | BSL-1.0 |
| [Eigen](https://eigen.tuxfamily.org/) | 矩阵与几何 | Bzlmod | MPL-2.0 |
| [nlohmann/json](https://github.com/nlohmann/json) | JSON | Bzlmod | MIT |
| [stb_image_write](https://github.com/nothings/stb) | PNG/JPEG 编码 | `third_party/stb/` 固定单头文件 | Public Domain / MIT |
| EGL / OpenGL | 离屏渲染接口 | 系统库（无 GPU 时由 Mesa llvmpipe 软件渲染） | 系统许可 |

场景资产与第三方代码的许可证文本随对应目录保留；`sim/` 自身代码遵循仓库许可。

## 测试与校验

```sh
# 规划器回归（FK 参考值、IK、默认 24 视角/76 航点、非法/不可达输入）
bazel --output_user_root=/tmp/bazel-armgs test //sim:planner_test

# 数据集自检
./bazel-bin/sim/validate_dataset datasets/sim_YYYYMMDD_HHMMSS

# 上位机类型检查、构建与测试
npm --prefix web run typecheck
npm --prefix web run build
npm --prefix web test     # 既有 bridge 测试依赖 bazel-bin/gs_orbit；先 bazel build //:gs_orbit 可全绿（本次 32/32 通过）
```

## 已知限制与后续路线

1. **覆盖不是全周**：默认只覆盖 158°–202°（44°）方位弧与 3 层仰角。限制主要来自 J5 腕部关节限位（relaxed 解 q5≈1.62 rad > 实际 1.22 rad）与相机安装朝向，不是规划器 bug；放宽限位后虽可覆盖 90°–270°，但与真实硬件不符。首期按用户决定不追求全周，只在可达弧尽量均匀多层采集；若后续需要背面/全周，可选转台、调整相机支架安装角或移动目标/机器人基座，并重新标定与评估。
2. **3DGS 训练未验证**：本机 `nvidia-smi` 报 NVML 初始化失败，未确认可用 CUDA/GPU；未安装/运行 Nerfstudio、3DGS 或 gsplat。`transforms.json` 仅通过自检器检查，未实际被 Nerfstudio 解析；导出可被训练器直接读取的结论仍待验证。仿真只导出 24 帧演示规模，未做 50–100 帧质量评估。
3. **sim-to-real 差距**：不模拟真实相机噪声、镜头畸变、曝光/白平衡、运动模糊、光照/材质、控制器回差、通信延迟、线缆碰撞与安全联锁；手眼外参虽来自真实标定，但真机绝对位姿误差与独立验证尚未做。
4. **误差注入与覆盖指标未做**：`validate_dataset` 尚未计算相邻视角重叠率、物体表面覆盖率、深度有效率；4.6 节的平移/旋转扰动注入仅在设计阶段。
5. **碰撞与运动简化**：胶囊碰撞沿用现有规划器，不覆盖线缆/夹具；相机调姿由 mocap 直接写入，未模拟腕部负载与柔性；未做网格级碰撞对照。
6. **点云为当前帧**：`/armgs/points` 不是累积点云，约每 100 ms 发布；3D 面板中的轨迹与点云仅用于观察，不作为精度证据。
7. **仅 x86_64 构建**：`MODULE.bazel` 拉取 MuJoCo 的 Linux x86_64 包，尚未配置 aarch64/Jetson 交叉构建。
8. **采集完成后再次开始需先回零**：`done` 后机械臂停在最后一个视角，直接 `start` 会因当前位姿到首视角的关节路径碰撞返回 HTTP 400（「请先回零再开始」），这是有意的安全预检；先点「回零」即可。`plan`/`reset` 后参数状态也会按接口约定变化，非法规划参数会保留到下次规划。
9. **3D 默认取景偏下**：当前 3D 相机默认位置使场景集中在视口下半部、上方留白较多；不影响仿真与采集，可按需调整面板相机或后续再调默认值。
10. **规模与清理**：`datasets/` 不纳入版本库；`--auto` 每次新建目录，需要定期清理或接入制品管理。

后续优先级：P1 真机单场景与独立位姿验证 → 3DGS 训练/评测闭环（见 [feasibility.md](docs/feasibility.md) 第 5、7 节）→ 按需再评估全周覆盖改造与误差注入。
