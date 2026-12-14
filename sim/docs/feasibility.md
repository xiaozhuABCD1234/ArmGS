# ArmGS 自动采集 3DGS 数据集与相机位姿可行性分析

> 状态：v1.2（2026-12-15，补入 dm-nx 真机低速采集结果）。对象：松灵 AgileX PiPER + 腕部 G305，仓库现有真机链路与 MuJoCo 仿真（`sim/`）。**证据分级**：**【仿真已验证】** 仅在 MuJoCo 中跑通；**【已有】** 仓库已实现（含离线测试）；**【真机静态已验证】** 相机、CAN 反馈、点选与 3D 显示已实测；**【真机运动已验证】** 仅限 dm-nx 单场景、10% 低速、两次 24 视角自动环绕拍摄与执行中 3D 随动；**【真机待验证】** 位姿精度/重复性、急停与异常恢复、其他物体/更大弧段等；**【未验证】** 尚无数据（含 3DGS 训练）。未特别标注的阈值均为待校准目标，不引用未实测的精度/画质数值。
> 说明：仿真实现、运行方式与已知限制见 [sim/README.md](../README.md)，接口契约见 [api.md](api.md)；实测结果见 4.8、4.9 与 7。本次重点验证**用仿真测试机械臂轨迹规划**，并已在真机上完成一次低速自动环绕拍摄：上位机点选目标 → 规划 → 3D 关节运动 → 执行/拍摄；**3DGS 训练与 Nerfstudio 实际解析本次均未运行**。

## 1. 结论摘要

**可以做，但必须分三层看；当前有仿真层闭环和 dm-nx 单场景低速实拍记录，没有任何 3DGS 训练验证结论，也没有实机精度/画质结论。**

- **仿真层（P0，已完成【仿真已验证】）**：用官方 PiPER/AGX 模型在 MuJoCo 4.1.0 中复现腕部相机、环绕规划、停稳拍摄、`transforms.json` 导出和 Lichtblick 上位机。无人干预自动采集 24 视角 / 74 航点（约 18 s），数据集自检通过；上位机实测「点选顶面+桌面 → 带入并规划 → 3D 关节随动 → 执行 → 回零」，点选得到的中心与 `target.json` 同时通过真机规划器 `gs_orbit --target --scene` 的 IK/碰撞预检（74 航点）。**仿真通过只证明「规划—采集—导出—显示」软件链路与格式自洽，不能证明真机精度或 3DGS 画质。**
- **覆盖范围的关键实测发现（影响“全周”目标）**：使用真实 `work/handeye.json` 安装方式与现有 J5 腕部限位（±1.22 rad）时，连续可达弧只有方位 **158°–202°（44°）**，3 层仰角 50°/60°/70° 共 24 视角 / 74 航点；更宽的弧（如 40° 起 220°）因 IK/分支跳变被规划器干净拒绝。默认仰角由 45/57/69 调为 50/60/70：用「顶面+桌面」点选得到真实物体中心 z≈0.074 m 时，旧仰角在第二层触发 IK 分支跳变，新仰角同时覆盖默认中心与点选中心。放宽关节限位后虽可在 90°–270° 求解，但所需 q5≈1.62 rad 超出真机 ±1.22 rad，不能作为真机方案。旧实机轨迹 `work/r18b.csv` 也只覆盖约 170°–190°，与仿真限制一致。**已与用户确认：首期不要求 3DGS 全周覆盖，按可达弧尽力采集**；若后续需要背面/全周，需在转台、相机支架安装角、目标/臂位中至少改造一项并重新标定。
- **真机层（P1，单场景低速采集已跑通【真机运动已验证（低速/单场景）】）**：PiPER 驱动、G305 采集、手眼标定、`gs_orbit`（IK/碰撞预检与 MoveL 执行）、`gs_capture`（停稳自动采集）、`calibrate_capture`（手动标定采集）与 Nerfstudio 格式导出均已实现。2026-12-15 在 dm-nx（Jetson Orin NX + G305 USB3 + USB-CAN `gs_usb` 的 can1）完成两次真机低速（10%）自动环绕拍摄，每次 24 视角、约 2 分钟、无故障，详细记录见 4.9。最终数据 `orbit_real02`：中心 `(0.3699, 0.0013, 0.17)` m、半径 0.17 m、仰角 40/48/56°、8×3 视角、72 航点；覆盖玩偶正脸/身体/腿/支架，头顶最上沿仍略裁。首轮 `orbit_real01` 暴露了“顶面+桌面”中点在支架场景下偏低、裁掉头部的问题，保留作对比。执行期间用 `--no-camera` 关节桥接验证了 3D 随真实关节运动；结束后重启完整桥接，相机/点云/3D 正常。**未验证**：位姿精度/到位残差分布/重复性、手眼外参独立验证、急停与异常/失败恢复演练、曝光/畸变/时间同步、30–60 视角与覆盖/重叠门禁、其他物体/更大弧段。实机执行步骤与两轮结果见根 README「真机联调」一节。
- **训练层（P3，仓库尚未实现【未验证】）**：导出格式符合 Nerfstudio 约定（OpenGL 相机轴、逐帧内参；真机 PPM、仿真 PNG），splatfacto 理论上可直接读取，但**本次未实际运行 Nerfstudio 解析或训练**；官方 3DGS 需要 COLMAP 稀疏模型初始化，当前导出不含，需转换或改用随机/深度初始化并验证。仓库没有训练与评测代码。

**关键前置条件**：① 腕部手眼外参误差可控，并有独立于标定残差的验证；② 到位/回差与停稳判定可靠，记录实测位姿而非仅指令位姿；③ 曝光/白平衡固定，无运动模糊；④ 覆盖与重叠达标（首期接受可达弧，不要求全周）；⑤ 独立急停与安全联锁；⑥ 固定 held-out 划分与评测协议，避免训练视角自证。

**总体判断**：单场景、静态桌面、哑光有纹理物体的自动采集在工程上可行：P0 仿真闭环已完成并验证，真机低速单场景也已跑通一次 24 视角拍摄。但受腕部限位所限，当前方案只能覆盖约 44° 方位弧，不能支撑“全周 3DGS”；且实拍只有 24 视角、单场景、单次，未做精度与覆盖门禁。真机自动采集的重复性与「采集数据可直接训出可用 3DGS」仍需 P1–P3 实测与消融确认。

## 2. 目标与任务拆解

**目标**：给定静态桌面场景（物体中心、包围球半径、桌面高度、障碍球，见 [examples/scene.json](../../examples/scene.json)），机械臂携带腕部相机按规划轨迹移动，停稳后拍摄 RGB（真机附带深度）并记录相机与末端位姿，导出带相机位姿的 3DGS 数据集供训练与评测。

**范围边界**：单臂、桌面级静态场景、单物体或小组合、相机与末端刚性固连、线缆固定。首期不含动态物体、透明/强反光物体、大场景、多机协同与移动底盘。当前首期额外接受：覆盖限于可达弧（约 158°–202°、3 层仰角），不要求 360°。

| 子任务 | 输入 | 输出 | 验收要点 |
| --- | --- | --- | --- |
| 场景与目标 | 物体中心/半径、桌面、障碍 | 场景配置 | 包围球覆盖，轨迹可达 |
| 轨迹规划 | 半径、方位/扫掠、层仰角、张数、roll | 航点与拍摄点序列 | IK 可达、无碰撞、角间隔合规 |
| 运动执行 | 关节/末端目标、速度、场景 | 到位位姿与时间戳 | 到位误差、停稳、急停可用 |
| 拍摄与同步 | 曝光、停车窗口 | RGB、深度、内参、位姿 | 清晰、曝光一致、位姿同时刻 |
| 质量检查 | 图像、深度、位姿、物体模型 | 覆盖/重叠/有效深度报告 | 指标达标、异常可复现 |
| 导出 | 原始帧、标定、规划参数 | `transforms.json` + 图像 | 符合 Nerfstudio 约定，可追溯 |
| 训练与评测 | 数据集、划分、扰动配置 | 指标与渲染结果 | held-out 指标、位姿鲁棒性 |

## 3. 仓库现状盘点与缺口

### 3.1 仓库已有

- **PiPER 驱动与运动**：`piper-sdk-rs` SocketCAN，只读位姿；`gs_orbit --execute` 支持 MoveL、限速与从当前位姿到首点；执行时检查实测碰撞与每轴 0.035 rad 到位偏差，反馈过期、状态异常、单点 15 秒或 Ctrl-C 时停止下发后续目标。README 明确：已发送运动可能继续，退出不失能，Ctrl-C 不能替代急停。
- **相机**：G305 独立驱动与采集，848×530@30 FPS 彩色 + Y16 深度，帧同步并软件对齐深度到彩色；输出 `color.ppm`、`depth.pgm`、`camera.csv`；不采集位姿、不做畸变校正。
- **手眼标定**：离线共享外参点云配准（参考 RegHEC 移植），输出 `armgs.handeye/1` 的 `wrist` 模式 `T_ee_camera`；`stats` 记录视角数、匹配数、RMSE、条件数；无贝叶斯全局搜索；README 强调配准残差不能代替外参误差，需独立位姿验证。
- **规划与预检**：`gs_orbit` 支持单层圆弧与多层半球（层间反向扫描、过渡点不拍摄、最小 3° 间隔），按 DH 参数求 IK（阻尼最小二乘、关节限位），用胶囊体检查桌面、自碰撞与障碍球，并提示 Euler 跳变/万向锁风险。执行模式必须提供场景文件。
- **采集与导出**：`gs_capture` 只读反馈，以 0.5 秒内平移 ≤0.5 mm 且旋转 ≤0.002 rad 判定停稳，前后复核，按 1 cm/0.035 rad 去重；`calibrate_capture` 手动采集标定视角。导出 `transforms.json`：`camera_model: OPENCV`，逐帧 `file_path`、`transform_matrix`（OpenGL 相机轴、相机到基座）、`w/h/fl_x/fl_y/cx/cy`；不生成 COLMAP 或初始点云，深度与时间戳仅留在原始目录。
- **上位机**：复用 Lichtblick 的 3D/图像/点云/轨迹显示与目标点选；**「轨迹测试」面板**（`web/src/panels/sim/`）已集成，可点选带入目标、规划、执行/暂停/停止/回零/jog，并显示实时相机、缩略图与残差。仿真补齐 `/armgs/depth`、`/armgs/pick` 与同时间戳 RGB-D，点选可用；3D 面板通过自建 `JointStateAnimator` 扩展把 `/joint_states` 写回 URDF，机械臂随关节实时运动。
- **MuJoCo 仿真（新增）**：`sim/` 提供 C++20 仿真、规划、采集、数据集校验与单端口 Web 服务，详见 3.2 与 4.8。

### 3.2 仿真已实现什么【仿真已验证】

- **场景与模型**：MuJoCo 4.1.0；官方 `agx_arm_urdf` 的 PiPER + AGX 夹爪网格与关节限位；桌面顶面 z=0；Poly Haven CC0 小黄鸭与木纹；EGL 离屏渲染（无 GPU 时 Mesa llvmpipe）；关节带 armature/damping，6 个电机由 PD + 重力补偿驱动。
- **腕部相机**：mocap body，848×530、fovy 65.82°、`fx=fy=409.47`、`cx=424`、`cy=265`，无畸变；每步按 `T_base_ee · T_ee_camera` 写位姿；手眼矩阵复用真实 `work/handeye.json`（复制到 `sim/config/handeye.json`）。
- **规划**：`planner.cpp` 移植现有 `src/kinematics.cpp` / `src/orbit.cpp`（DH、限位、胶囊碰撞、环绕几何），增加锚点播种与连续分支跟踪；默认 24 视角 / 74 航点；默认仰角 50/60/70 同时覆盖默认中心与点选中心；宽弧不可达时 `valid=false` 且原因可读。
- **运动与采集**：状态机 `idle/running/paused/done/error/homing`，阶段 approach → follow → settle(0.35 s) → capture；支持开始/暂停/继续/停止/回零/复位/手动 jog；回零优先直连观察位（与 `seed_rad` 相同），末视角直连会碰撞时自动经收拢位两段回零；写 `images/*.png`、`depth/*.pgm`、`previews/*.jpg`、`views/*.json`、`transforms.json`、`manifest.json`、`poses.csv`，元数据原子替换；`--auto` 约 18 s 完成。
- **校验**：`//sim:validate_dataset` 检查 PNG/尺寸、内参一致、位姿刚体性、manifest/poses 对齐、目标重投影、光轴指向、跟踪残差与覆盖集合；默认轨迹通过，数字见 4.8。
- **Web 与服务**：单端口 8765 静态托管 `web/dist` + REST + Foxglove WS；话题 `/robot_description`、`/joint_states`（20 Hz）、`/armgs/color`、`/armgs/depth`、`/armgs/intrinsics`、`/armgs/pick`、`/armgs/points`、`/armgs/plan`、`/armgs/tf`；「轨迹测试」面板显示状态、当前关节、参数、实时相机、缩略图与残差，并支持全部控制命令；「扫描目标」可直接点选并带入。
- **不覆盖**：真实相机噪声/畸变、真实光照/材质、控制器回差、通信延迟、线缆碰撞、安全联锁；不证明真机精度与画质；不含 3DGS 训练；不自动评估相邻重叠率/表面覆盖率/有效深度率；尚未做误差注入与网格级碰撞对照。

### 3.3 真机还缺什么【真机待验证】

1. 单场景低速采集已跑通（4.9），但还缺重复性、到位精度/回差、失败恢复与验收记录；运行中急停与异常演练未做；
2. 手眼外参独立验证、到位精度/回差与重复性实测；
3. 曝光/白平衡固定、运动模糊、镜头畸变与去畸变、相机—机械臂时间同步（现仅两次读数端点复核，不能检测中途运动后回原位）；
4. 覆盖/重叠/有效深度的自动评估与门禁（仿真校验器目前只做覆盖集合与位姿/指向检查）；
5. 训练评测管线（含 COLMAP/初始化/held-out 协议）；
6. 急停、限速、工作区隔离与现场安全流程；
7. 数据集元数据与版本管理（场景、标定 hash、规划参数、代码版本、采集时间）——仿真已有 `manifest.json`，真机导出尚未统一。

## 4. 技术方案

### 4.1 仿真数字孪生

- 用官方 PiPER/AGX 夹爪网格建模（`sim/model/scene.xml` + `agx_arm_urdf`），关节限位与 `kinematics.cpp` 一致；桌面顶面 Z=0，与 `table_z_m` 对齐。
- 腕部相机用 mocap body，每个物理步按 `T_base_camera = T_base_ee · T_ee_camera` 写入位姿；内参由 848×530 与实测 fovy=65.82° 给出（`fx=fy=409.47`、`cx=424`、`cy=265`）。
- 采集按物理时间步推进，到拍摄点等待 0.35 s 稳定再渲染，等价于真机「停稳后拍摄」，但无真实曝光与运动模糊；导出 `transforms.json` 与真机同一 schema，仿真元数据另放 `manifest.json` / `poses.csv` / `views/*.json`。
- 渲染走 EGL 离屏；无 GPU 的机器回退 Mesa llvmpipe。仿真配置与依赖见 [sim/README.md](../README.md)。

### 4.2 腕部相机与坐标约定

- 相机坐标：光学系 +Z 向前、+X 右、+Y 下；导出翻转 Y/Z 得 OpenGL 相机系（+X 右、+Y 上、+Z 向后，-Z 为观察方向；世界 +Z 向上；像素中心），与 Nerfstudio 一致；`scan.cpp`/`capture_session.cpp` 已做该翻转。
- 位姿链：`T_base_camera = T_base_ee(实测) · T_ee_camera(手眼)`；真机用拍摄时刻实测末端位姿，仿真用 MuJoCo 实际末端位姿（不是指令值）乘同一手眼矩阵，并与规划目标比较记录残差。
- 当前导出为针孔、无畸变参数，不含 `k1/k2/p1/p2`；G305 畸变需实测，若显著则去畸变或补参数。注意 OpenCV 与 Nerfstudio 像素原点差异（角点 vs 中心），转 COLMAP 时核对 `cx/cy` 半像素偏移。

### 4.3 轨迹规划与碰撞

- 沿用环绕/多层半球策略：方位角、仰角、半径、roll 决定视角；层间反向扫描、过渡点不拍摄；最小 3° 间隔兼顾重叠与效率。规划阶段做 IK 与胶囊碰撞预检，执行前检查到首点移动；真机执行必须提供场景文件，先空跑/低速再 `--execute`。
- 仿真实测：默认参数下仅 158°–202°（44°）连续弧可达，3 层共 24 视角 / 74 航点；40° 起 220° 的宽弧被干净拒绝。限制来自 J5 腕部限位（±1.22 rad）与相机安装角，详见第 1 节与 4.8。
- 局限：采样可能漏掉点间碰撞，胶囊不覆盖线缆/夹具，MoveL 选解与插值可能不同；真机需独立验证整条路径并做好限位与急停。仿真可用网格级碰撞对照（尚未做）。

### 4.4 停稳拍摄与时间同步

- 真机沿用「0.5 秒稳定窗口 + 前后位姿复核 + 去重」；这只能检查端点差异，无法发现中途运动后回原位，也无硬件同步。建议固定曝光/增益/白平衡，增加等待帧数，记录曝光时间与前后位姿，必要时硬件触发或外部同步，并实测停稳窗口与首帧延迟。
- 仿真在物理步进稳定后（约 0.35 s 窗口）渲染，无同步问题；流程上保留了「移动—停稳—拍摄」的状态机与稳定耗时记录，避免过快掩盖时序问题。

### 4.5 数据格式与目录

保持「原始采集（可追溯、可重导出）+ 训练数据集（可直接读取）」两层：

```text
captures/<scene>/session_001/001/{color.ppm,depth.pgm,camera.csv,pose.csv}
captures/<scene>/handeye.json
datasets/<scene>/images/frame_001.ppm ...
datasets/<scene>/transforms.json

datasets/sim_<UTC时间戳>/
├── images/000.png ... 023.png
├── depth/000.pgm  ... 023.pgm
├── previews/000.jpg ... 023.jpg
├── views/000.json ... 023.json
├── transforms.json
├── manifest.json
└── poses.csv
```

- `transforms.json` 已符合 Nerfstudio 的 `frames` 结构（逐帧内参、OpenGL `transform_matrix`、`file_path`）：真机图像为 PPM，仿真为 PNG。PPM 理论上可由 Pillow 读取，但**本次未实际运行 Nerfstudio 解析/训练**，格式结论只来自自检器与 schema 对照；部分 3DGS 工具链偏好 PNG/JPEG，建议必要时转换并保留母版。
- 深度未写入 `transforms.json`。仿真深度为 16-bit 大端 PGM（毫米，0 无效），真机为对齐后的 PGM；若启用深度监督/初始化，可加 `depth_file_path` 与 `depth_unit_scale_factor`（Nerfstudio 约定深度为毫米、0 未知，默认 1e-3），需核对 `mm_per_unit`、大端序与图像对齐。
- 仿真已实现 `manifest.json`（场景/规划参数/手眼/内参/逐帧残差/约定/版本）与 `poses.csv`；真机仍建议补 `metadata.json`（标定 hash 与 `stats`、代码 commit、采集时间、曝光、仿真/真机标记）。
- 仿真的 `validate_dataset` 仅检查格式、位姿自洽、目标指向与覆盖集合，不是训练可用性验证；`valid=true` 不代表图像质量或 3DGS 重建质量。

### 4.6 位姿真值与手眼标定误差传播

记末端误差 `(e_ee, ω_ee)`、手眼误差 `(e_he, ω_he)`、光心力臂 `r`，一阶近似下：`ω_cam ≈ ω_ee + R_ee ω_he`；`e_cam ≈ e_ee + R_ee e_he + ω_cam × r`。力臂会放大旋转误差：例如 `|r|≈0.1 m` 时，0.5° 姿态误差对应约 0.9 mm 位置偏差，1° 对应约 1.7 mm。关节零偏、DH 误差、控制器选解、回差、负载与温漂都会进入末端误差；厂商标称 ±0.1 mm 是重复定位精度，不等于绝对位姿精度。

**验证与预算**：仿真做误差注入（平移 0.5/1/2/5 mm、旋转 0.1/0.25/0.5/1/2° 扰动），得到指标随误差的下降曲线以反推预算；真机做独立验证：用不参与标定的独立视角比较重投影/点云残差，用固定靶标核对 `T_base_camera`，多姿态重复测量静止靶标并比较两套重标定外参。`rmse_m` 只是配准残差，不能单独作为外参精度结论；COLMAP/相机位姿微调可交叉检查，但会掩盖机器人位姿误差，不能替代外参验证。

**本次仿真实测的边界**：`validate_dataset` 给出的跟踪残差（最大 0.979 mm / 0.0033 rad）是 MuJoCo 实际末端位姿相对规划器 FK 目标的偏差，重投影（最大 3.31 px）与光轴误差（最大 0.463°）反映几何自洽，**都不是手眼外参误差**。`handeye.json` 的 RMSE 5.27 mm 是标定配准残差，不能当作外参精度。误差注入尚未实施。

### 4.7 点云/深度与覆盖指标

- 真机深度对齐到彩色后按针孔反投影到基座系；仿真深度与彩色由同一相机模型渲染，天然对齐。G305 官方定位为腕部近距双目相机（约 4–100 cm，近距亚毫米级宣称），实际精度需在目标物距、材质与光照下实测；反光、透明、黑色与边缘易缺失。
- 质量指标（阈值待 P0/P1 校准，均为目标而非已验证结论）：**视角覆盖**（方位/仰角/物距分布、每层张数）；**物体表面覆盖**（采样点被 ≥k 个视角有效可见的比例，底部/遮挡面单列）；**相邻重叠率**（共同可见表面比例，仿真用网格真值、真机用深度点云，建议 ≥60%–70%）；**有效深度率**与清晰度/曝光一致性；**位姿一致性**（到位残差、重复性、手眼独立验证误差）。
- 本次仿真只实现了视角覆盖集合、目标指向与跟踪残差检查；**尚未计算**相邻重叠率、物体表面覆盖率与有效深度率。真机 `orbit_real02` 同样只有 24 视角、约 44° 方位弧，背面与底部没有覆盖，玩偶头顶最上沿略被裁切；首期按用户决定接受该范围，指标目标与门禁待 P1 校准。

### 4.8 仿真实测结果与验收记录

环境：x86_64 Linux，MuJoCo 4.1.0，EGL 回退 llvmpipe 软件渲染；手眼矩阵来自真实标定 `work/handeye.json`（19 视角，RMSE 5.27 mm、条件数 151.1，仅作安装外参）。

| 项目 | 实测值 |
| --- | --- |
| 自动采集命令 | `./bazel-bin/sim/armgs_sim --auto --out datasets` |
| 自动采集数据集 | `datasets/sim_20261214_154528`（24 帧，约 38 MB；`datasets/` 已忽略） |
| UI 流程数据集 | `datasets/sim_20261214_154618`（24 帧，约 36 MB；经点选顶面+桌面 → 用于轨迹测试（自动规划 24/74）→ 开始执行 → 完成 → 回零；校验通过：最大 3.66 px / 平均 2.75 px / 0.512° / 1.075 mm · 0.003 rad / 2.869e-15） |
| 目标点选与 target.json | 仿真相机点选顶面 `(430,160)` 与桌面 `(120,90)`，得到中心 `(0.3209, -0.0017, 0.0745)` m；`wrist_matrix` 与 `handeye.json` 逐元素一致；同一 `target.json` 交 `gs_orbit --target ... --scene sim/config/scene.json` 通过 IK 与碰撞预检（74 航点） |
| 规划结果 | `valid=true`，24 视角 / 74 航点；方位 158°–202°，仰角 50°/60°/70°，每层 8 张 |
| 耗时 | 自动采集 `elapsed_s=18.071`；UI 执行（含拍照与截图等待）约 20–25 s |
| 图像/深度 | 848×530 PNG（8-bit RGB）；16-bit 大端 PGM 深度（毫米，0 无效）；预览 JPEG |
| `validate_dataset` | **通过**：自动集最大重投影偏离 3.37 px（平均 2.66 px）/ 光轴 0.471° / 跟踪残差 0.999 mm · 0.003 rad / 刚体 3.158e-15；UI 集 3.66 px（平均 2.75）/ 0.512° / 1.075 mm · 0.003 rad / 2.869e-15 |
| `//sim:planner_test` | 通过：FK 参考值、IK 回代、24 视角/74 航点、默认中心与点选中心均可达、半径与光轴、视角 `ee_xyz/camera_xyz` 与 FK/手眼链一致、重复规划一致、非法参数拒绝、宽弧不可达拒绝 |
| REST | 默认 plan（24/74）；start→pause（2/24 暂停，2 s 后仍为 2）→resume→done；start→stop（3/24 停止，目录与 3 帧 `transforms.json` 保留）；home（观察位 `[0.9518,1.1104,-0.5279,-0.7906,1.1288,1.8209]`；末视角直连碰撞时自动经收拢位 `[0.2,1.1,-1.0,0.3,0.55,-0.2]` 两段回零）；reset（清空规划/采集状态、回观察位、不删磁盘数据）；合法 jog 与超限 jog（400）；非法 plan（radius=0.6 → `IK 未收敛`，`valid=false`） |
| Web/服务 | `http://127.0.0.1:8765/` 单端口；Playwright 实测：点选并冻结画布 → 下载 `target.json` → 用于轨迹测试自动规划 → 开始执行 → 完成 → 回零 → 去点选目标；3D URDF 随 `/joint_states` 运动（jog 前后与执行中截图可见，仿真端关节 20 Hz 广播）；24 张缩略图、残差、数据集路径、实时相机正常；控制台无 error（有 followTf/Disposing renderer warning，不影响） |

**P0 验收对照**：

- [x] 无人干预完成一次完整采集：`--auto` 与面板「开始执行」均完成 24 视角，自动退出/进入 done。
- [x] `/api/state` 与 [api.md](api.md) 字段一致；面板轮询与控制命令正常。
- [x] 目标点选可用：仿真发布 RGB-D、同时间戳与 pick 元数据；点选顶面+桌面得到中心并生成可被 `gs_orbit --target` 接受的 `target.json`。
- [x] 轨迹规划测试闭环：点选目标 → 自动带入并规划（24/74）→ 执行；3D 面板 URDF 随 `/joint_states` 实时运动；暂停/继续/停止/回零/复位/jog 均可用；回零回到可点选的观察位。
- [~] 导出可被 Nerfstudio 解析：`transforms.json` 通过 schema/几何自检，**未实际运行 Nerfstudio 解析或训练**，因此只能标为“格式自检通过”，不能标为已验证。
- [x] IK 不可达/参数非法时 `plan.valid=false` 且原因可读；宽弧与非法参数均有测试。
- [x] 重复运行视角数一致（24；`planner_test` 校验确定性）；停止/暂停保留已保存视角与 `transforms.json`。
- [x] 无数据丢失：元数据原子写入；已保存视角逐帧落盘。
- [x] **不把仿真结果当真实机精度/画质证据**：本文档与 README 均明确边界。

**已知行为/限制（实测）**：

- 采集 `done` 后机械臂停在末视角，直接再次 `start` 会因「当前位姿到首个视角的关节路径碰撞」返回 HTTP 400 并提示先回零；点「回零」会先收拢再进观察位，随后可开始（这是安全预检，不是随机失败）。
- 点选目标可达性有边界：默认仰角 50/60/70 覆盖当前小黄鸭的默认中心与「顶面+桌面」中心（z≈0.074）；极偏目标中心或更大半径仍可能报 `IK 分支跳变/未收敛`，需调半径、仰角或起始/扫掠角。
- 3D 面板默认取景偏下，上方留白较多；不影响仿真、采集与数据，后续可调默认相机。
- 3D 关节动画由 ArmGS 的 `JointStateAnimator` 场景扩展驱动；Lichtblick 自带 Urdfs 只显示关节设置不更新姿态。真机桥接已补 `--joints`（`piper --joints` → 20 Hz `/joint_states`）与 `--urdf`/`--mesh-base`；2026-12-15 在 dm-nx 静态联调通过（URDF 网格加载、当前关节姿态一致），并在两次低速实拍中验证运动中的 3D 随动。`--no-camera` 原先只声明 `/robot_description` 不发送导致 3D 为空，已改为每秒重发 URDF 并补回归测试。
- 非法 `plan` 请求会把非法参数保留在后端 `params` 中（`plan.valid=false`），需重新填写或规划；`reset` 恢复默认参数并回到观察位。
- 缩略图条带为横向懒加载：初始加载 16 张，横向滚动后 24/24 均加载。
- `/api/state` 的 `sim_time_s` 是服务启动以来的仿真时间，不是本次采集耗时；采集耗时应看 `--auto` 的 `elapsed_s` 或自行计时。

**未完成/不在 P0 范围**：Nerfstudio/3DGS 实际解析与训练；相邻重叠率、表面覆盖率、有效深度率；误差注入与网格级碰撞对照；全周覆盖（已确认首期不做）；真机低速采集已于 2026-12-15 完成（见 4.9），但到位精度、重复性、急停/异常恢复与独立位姿验证仍未做。

### 4.9 真机低速采集实测（dm-nx，2026-12-15）【真机运动已验证（低速/单场景）】

设备与链路：Jetson Orin NX（aarch64）+ G305（USB3）+ PiPER（`gs_usb` USB-CAN，`can1`）；部署目录 `~/Projects/armgs-web`。执行期间停完整桥接释放相机，另起 `--no-camera` 关节桥接；`gs_orbit --execute` 独占 G305 并按 10% 速度发送 MoveL。现场确认后执行，急停在手边；同一时间只有 `gs_orbit` 发送运动指令。

| 项目 | 首轮 `orbit_real01` | 第二轮 `orbit_real02`（最终） |
| --- | --- | --- |
| 目标中心 | (0.3699, 0.0013, 0.1204) m（顶面+桌面中点） | (0.3699, 0.0013, 0.17) m（手动抬到玩偶中部） |
| 场景 | `object_radius_m=0.05`，观察位种子 | `object_radius_m=0.06`，观察位种子 |
| 轨迹 | r=0.16 m，仰角 50/60/70°，8×3=24 视角，74 航点 | r=0.17 m，仰角 40/48/56°，8×3=24 视角，72 航点 |
| 起始移动 | 折叠位 → 首点：MoveJ 11 步（`--goto-start-joint`） | 首轮末位 → 新首点：笛卡尔接近 16 步，0.167 m / 0.92 rad（`--goto-start`） |
| 速度/耗时 | 10%，约 1 分 54 秒 | 10%，约 1 分 53 秒 |
| 结果 | `Saved 24 views`；`robot_status=0`，无故障 | `Saved 24 views`；`robot_status=0`，无故障 |
| 取景 | 仅腿/支架，玩偶头部被裁 | 正脸/身体/腿/支架完整；头顶最上沿略裁 |

- **数据与自检**：每轮 24 视角（3 层仰角 × 8 方位，方位 158°–202°），848×530；每视角保存 `color.ppm`、`depth.pgm`、`pose.csv`、`camera.csv`，`transforms.json` 24 帧。`orbit_real02` 逐帧文件完整；相机位置与目标参数一致（r=0.170 m、仰角 40.1/47.9/56.0°、方位 158–202°），24 个相机位姿互异（最小间距 0.010 m）。数据在 `~/captures/orbit_real02`，本地副本 `captures/orbit_real02`；`orbit_real01` 保留作对比。
- **取景问题（首轮 → 第二轮）**：`top + table` 只按物体顶面与桌面求中点；玩偶实际站在约 0.12 m 高的支架上，中点落在支架顶，导致头部出画。把中心抬到 z=0.17 m 并改为 r=0.17 m / 仰角 40/48/56° 后重新通过 72 航点 IK/碰撞预检；更高的中心或更大的半径（如 z=0.18/r=0.18、z=0.18/r=0.16 配 40/50/60）在更高仰角层被 IK/限位拒绝。头顶仍略裁，完整包含头顶需要改变安装角、目标位或进一步降低仰角并重新评估。
- **起始移动的碰撞发现**：从首轮末位到新首点的关节空间插值在胶囊模型下有 120/241 个采样与玩偶包围球相交（腕部相机扫过玩偶）；笛卡尔直线接近 16 步无碰撞且 IK 连续，实际用 `--goto-start` 成功通过。说明“有规划器预检”不等于任意关节插值都安全，换首点时仍需单独检查当前位姿到首点的路径。
- **3D 随动**：`--no-camera` 原先只声明 `/robot_description` 而不发送，3D 面板为空；现在每秒向已连接观看者重发 URDF，执行期间 3D 机械臂随真实关节运动（截图见根 README `real_3d_follow.png`），web 测试 43/43。
- **结束状态**：机械臂停在第二轮最后一个视角（仰角 56°、方位 202°），仍使能、`robot_status=0`；没有自动回零命令，需人工/示教回位或另规划。重启完整桥接后相机/点云/3D 正常（`real_final.png`）。
- **仍未验证**：到位精度/残差分布/重复性、手眼外参独立验证、急停与异常/失败恢复演练、时间同步、曝光/白平衡/畸变、30–60 视角与覆盖/重叠指标、其他物体/更大弧段、3DGS 训练。两轮各 24 视角，低于 P1 的 30–60 张目标。

### 4.10 开源组件与许可证

| 组件 | 用途 | 分发方式 | 许可证 |
| --- | --- | --- | --- |
| [MuJoCo](https://github.com/google-deepmind/mujoco) 4.1.0 | 物理仿真与离屏渲染 | Bzlmod 下载 x86_64 包，不入库；`third_party/mujoco/` 仅构建适配 | Apache-2.0 |
| [agx_arm_urdf](https://github.com/agilexrobotics/agx_arm_urdf) | PiPER + AGX 夹爪 URDF/网格 | 复制到 `sim/model/agx_arm_urdf/`，保留 LICENSE | MIT |
| [Poly Haven](https://polyhaven.com/) | 小黄鸭 `rubber_duck_toy`、木纹 `wood_table_001` | 转换后放 `sim/model/object/`，见其 README | CC0 1.0 |
| [Lichtblick](https://github.com/lichtblick-suite/lichtblick) | 3D/图像/消息管线 | 子模块 `third_party/lichtblick`（v1.32.0） | MPL-2.0 |
| Boost.Beast / Boost.Asio | HTTP + WebSocket 服务端 | Bazel 依赖 | BSL-1.0 |
| [Eigen](https://eigen.tuxfamily.org/) | 矩阵与几何 | Bzlmod | MPL-2.0 |
| [nlohmann/json](https://github.com/nlohmann/json) | JSON | Bzlmod | MIT |
| [stb_image_write](https://github.com/nothings/stb) | PNG/JPEG 编码 | `third_party/stb/` 固定头文件 | Public Domain / MIT |
| EGL / OpenGL | 离屏渲染接口 | 系统库（llvmpipe 回退） | 系统许可 |

## 5. 3DGS 训练验证方案

**当前状态：未运行【未验证】。** 本机 `nvidia-smi` 报 `Failed to initialize NVML: Unknown Error`，未确认可用 CUDA/GPU，也未安装 PyTorch/Nerfstudio；因此下面只是待执行方案，不能作为已验证结论。

- **训练器**：先用 [Nerfstudio](https://docs.nerf.studio/) 的 splatfacto（读取 `transforms.json`，支持随机或点云初始化）验证格式与位姿；官方 [3DGS](https://github.com/graphdeco-inria/gaussian-splatting) 与 [gsplat](https://github.com/nerfstudio-project/gsplat) 作对照。官方实现按 COLMAP 目录组织并默认用 SfM 稀疏点初始化，需 COLMAP 重建或转换，也可评估深度/点云初始化；其管线通常要求去畸变后的 PINHOLE/SIMPLE_PINHOLE 相机。
- **数据划分**：按视角几何留出 held-out（整层、连续扇区或独立新轨迹），不在相邻帧随机抽；建议训练:测试约 8:2 或 9:1，并另设「同场景不同轨迹」测试。固定划分与种子，测试集不参与调参/早停。
- **指标**：PSNR、SSIM、LPIPS，分别报告全图与物体区域、均值与最差/分位视角；可选深度误差、Chamfer/法线一致性；定性检查 floaters、模糊与遮挡伪影。
- **位姿扰动鲁棒性**：使用 4.6 的扰动级别，分别做「真值位姿训练 / 扰动位姿评测」（模拟标定误差）与「扰动位姿训练 / 真值评测」；记录指标随平移、旋转与方向的变化。仿真可真值得到干净敏感度曲线；真机以独立验证误差范围作扰动输入。
- **训练配置与数据量**：记录分辨率、迭代数（先默认 30k 级，再做 5k–15k 消融）、SH 阶数、初始化、GPU 与耗时、是否用曝光补偿/深度正则（官方新版已集成，需确认版本）。先以 20–30 张验证格式与闭环（当前仿真恰有 24 张，可先做最小解析测试），再以 50–100 张评估质量；视角数、层数、半径通过消融确定，不预设「越多越好」。
- **验收**：训练器无需改格式即可读取；完成基线并给出 held-out 报告；位姿扰动曲线可复现；失败案例与边界（反光/遮挡/底部）有记录；与 COLMAP 精化位姿对照明确。

## 6. 关键风险与对策

| 风险 | 影响 | 对策 / 验证 |
| --- | --- | --- |
| 可达覆盖弧窄（J5 限位/相机安装角） | 背面、底部无视角，3DGS 无法全周重建 | 首期按可达弧 44°/3 层采集并在文档中明确范围（已确认用户接受）；若需全周，用转台、改相机支架安装角或调整目标/臂位，并重新标定与验证 |
| 3DGS 训练/解析未验证 | 格式“可被 Nerfstudio 读取”的结论没有实证 | 在可用 GPU 上先跑 Nerfstudio 解析与 20–30 张基线，再评估 50–100 张；记录失败与耗时；不要用自检器代替训练器 |
| 手眼外参误差 | 位姿系统偏差、重影/模糊 | 独立验证、多姿态标定、误差注入定预算、拆装/碰撞后重标定、记录 hash；配准 RMSE 不能单独作结论 |
| 到位/回差与关节零偏 | 实测位姿与真值不一致 | 低速 MoveL、实测位姿、重复性测试、避免极限与奇异、收紧门限（0.035 rad 偏松，按末端误差评估）；仿真已用实际位姿记录残差 |
| 曝光/白平衡浮动 | 亮度不一致、3DGS 伪影 | 固定曝光/增益/白平衡、停稳后再拍、记录曝光、必要时曝光补偿 |
| 运动模糊 | 高频细节丢失 | 停稳窗口、等待帧数、低速运动、清晰度检测并重拍 |
| 反光/透明/弱纹理 | 深度缺失、视角间不一致 | 首期选哑光有纹理物体；漫射光、多视角；透明/反光留待后续 |
| 覆盖不足/遮挡 | 背面与底部质量差 | 当前已确认只覆盖 44° 弧、背面不拍，首期接受；后续加覆盖门禁、表面覆盖率、局部补拍 |
| 深度与 RGB 对齐 | 点云错位、深度监督失效 | 核对软件对齐、边缘剔除、时间戳、畸变；仿真/真机分别检查 |
| sim-to-real gap | 仿真结论不能外推 | 仿真只验证链路/格式/误差预算（本次仅到链路与格式自检）；真机独立验证；记录差异（噪声、光照、材质、延迟） |
| 安全急停 | 碰撞、设备损坏、人身风险 | 独立急停、限速、限位、碰撞预检、空跑、隔离、现场人员；Ctrl-C 不可替代急停 |
| 评测泄漏/过拟合 | 指标虚高 | 按轨迹/扇区划分 held-out、固定种子、测试集不调参、多场景报告、区分仿真与真机 |

## 7. 分阶段计划与验收标准

**P0 仿真闭环（已完成，2026-12-14）**
- 内容：MuJoCo 场景与腕部相机、目标点选与 RGB-D 发布、轨迹规划、自动采集、暂停/继续/停止/回零、`transforms.json` 导出、Lichtblick 面板（目标点选 + 轨迹测试 + 3D 关节动画）。
- 验收：无人干预完成一次完整采集；`/api/state` 与 [api.md](api.md) 一致；目标点选与 `target.json` 可用；轨迹规划可带入执行、3D 机械臂随关节运动；导出可被 Nerfstudio 解析；IK 不可达/碰撞时 `plan.valid=false` 且原因可读；重复运行视角数一致；无数据丢失；**不把仿真结果当真实机精度/画质证据**。
- 完成情况：除「导出可被 Nerfstudio 解析」只做到格式/几何自检（未实际运行 Nerfstudio）外，其余已实测通过；详见 4.8。

**P1 真机单场景**
- 内容：手眼标定与独立验证；材质可控单场景；`gs_capture` 或 `gs_orbit --execute` 采集；质量检查；Nerfstudio 基线训练。
- 验收：独立验证误差与到位重复性有实测分布并达到团队约定阈值（由 P1 数据确定）；采集 30–60 张且覆盖/重叠/有效深度率达标（首期按可达弧评估，不要求全周）；数据与导出完整可追溯；完成 held-out 报告；无安全事件。**P1 前必须确认急停与限速流程。**
- 进展（2026-12-15）：已在 dm-nx 用 `gs_orbit --execute` 以 10% 速度完成单场景两次 24 视角自动采集（`orbit_real01/02`）并验证 3D 随动，见 4.9；现场确认与限速已执行，但正式急停/异常演练、30–60 张、覆盖/重叠/有效深度门禁、独立位姿验证与 Nerfstudio 基线训练仍未完成。

**P2 多场景/自动化**
- 内容：3–5 个物体/材质场景；自动目标→规划→采集→质检→导出；失败恢复/续采/去重；覆盖自动评估；sim-to-real 对照；重标定触发；急停演练；按需评估全周改造（转台/安装角/目标位）。
- 验收：多场景可重复采集并自动给出门禁结论；统计成功率与失败模式；覆盖与重叠稳定达标；安全演练记录完整。

**P3 训练评测**
- 内容：标准化评测报告（指标、位姿扰动、数据量/初始化/训练器消融、失败案例）；与 COLMAP 精化位姿对照；明确边界。
- 验收：报告可复现（配置、种子、划分、版本齐全）；结论明确回答「自动采集数据集是否足以训练可用 3DGS」及在何种误差/覆盖/材质条件下成立。

**阶段门禁**：P0→P1→P2→P3 逐级放行；不得跨级宣称已验证；真机结论必须来自现场实测记录。

## 8. 待确认问题清单

1. **覆盖范围（已部分确认）**：首期按当前可达弧（约 44°、3 层）接受，不要求 360°；若后续要求全周/背面，是否允许转台、改相机安装角或移动目标/基座？带来的重标定与节拍成本是否可接受？
2. 真机型号、相机安装与线缆/夹具是否已固定？拆装后如何触发重新标定？
3. G305 是否支持固定曝光/增益/白平衡与硬件触发？畸变参数与时间戳对齐精度如何？
4. PiPER MoveL 的到位精度、回差与不同速度/负载下的重复性实测是多少？0.035 rad 门限是否合适？
5. 训练平台（GPU/工作站/Jetson）与训练器（Nerfstudio、官方 3DGS、gsplat）？是否必须 COLMAP 稀疏模型？
6. 数据集格式：PPM 保留？是否输出 PNG/JPEG、深度到 `transforms.json`、COLMAP 结构？`datasets/` 命名、版本与清理策略？
7. 场景范围与材质：只做哑光桌面物体，还是含反光/透明/大场景？物体尺寸与包围球如何确定？
8. 覆盖/重叠/有效深度的验收阈值、held-out 划分与基线指标由谁定？
9. 位姿误差预算（平移/旋转）目标是多少？是否允许用 COLMAP/相机位姿优化兜底或交叉检查？
10. 仿真只做链路验证，还是还做域随机化、噪声/畸变/延迟注入？仿真与真机数据集是否同协议对照？
11. 安全方案：急停形式、限速、工作区隔离、负责人；真机窗口与验收人？

## 参考资料

- [MuJoCo 文档](https://mujoco.readthedocs.io/) 与 [MuJoCo 源码](https://github.com/google-deepmind/mujoco)
- [agx_arm_urdf（AgileX 官方 URDF/网格）](https://github.com/agilexrobotics/agx_arm_urdf)
- [Poly Haven — Rubber Duck Toy](https://polyhaven.com/a/rubber_duck_toy)、[Wood Table 001](https://polyhaven.com/a/wood_table_001)（CC0）
- [Lichtblick](https://github.com/lichtblick-suite/lichtblick)；[Boost.Beast](https://www.boost.org/doc/libs/latest/libs/beast/doc/html/index.html)；[stb](https://github.com/nothings/stb)；[Eigen](https://eigen.tuxfamily.org/)；[nlohmann/json](https://github.com/nlohmann/json)
- Nerfstudio, *Data conventions*（坐标约定、`transforms.json`、深度字段、像素中心）：https://docs.nerf.studio/quickstart/data_conventions.html
- Nerfstudio 数据解析与训练模型源码（`Nerfstudio` dataparser；`Splatfacto` 随机/点云初始化）：https://github.com/nerfstudio-project/nerfstudio/blob/main/nerfstudio/data/dataparsers/nerfstudio_dataparser.py 、https://github.com/nerfstudio-project/nerfstudio/blob/main/nerfstudio/models/splatfacto.py
- Kerbl et al., *3D Gaussian Splatting for Real-Time Radiance Field Rendering*, SIGGRAPH 2023 / arXiv:2308.04079：https://arxiv.org/abs/2308.04079
- 3DGS 官方实现（COLMAP 目录、`convert.py`、训练与曝光补偿）：https://github.com/graphdeco-inria/gaussian-splatting
- gsplat（CUDA 高斯光栅化库）：https://github.com/nerfstudio-project/gsplat
- COLMAP 教程（SfM 稀疏重建与输出结构）：https://colmap.github.io/tutorial.html
- Zhang et al., *The Unreasonable Effectiveness of Deep Features as a Perceptual Metric*（LPIPS）：https://arxiv.org/abs/1801.03924
- Wang et al., *Image Quality Assessment: From Error Visibility to Structural Similarity*（SSIM）：https://doi.org/10.1109/TIP.2003.819861
- Horaud & Dornaika, *Hand-Eye Calibration*（AX=XB 经典问题）：https://arxiv.org/abs/2311.12655
- RegHEC 移植参考（手眼标定实现来源）：https://github.com/payam-nourizadeh/eye_hand_calib_pointcloud
- AgileX PiPER 产品规格（626 mm 臂展、1.5 kg 负载、±0.1 mm 重复定位精度）：https://global.agilex.ai/products/piper-6-dof-robotic-arm
- `piper-sdk-rs`（SocketCAN 后端）：https://github.com/vivym/piper-sdk-rs/tree/d36b849
- Orbbec Gemini 305（腕部近距双目 RGB-D 规格）：https://www.orbbec.com/gemini-305/
- 仓库内部文档：[README.md](../../README.md)、[sim/README.md](../README.md)、[sim/docs/api.md](api.md)、[examples/scene.json](../../examples/scene.json)、[web/README.md](../../web/README.md)
