# 控制后端接口约定（MuJoCo 仿真 / 真机桥接共用）

「轨迹测试」面板只认这一套 REST + Foxglove WS 协议，不区分后端。以下两种实现都提供它：

- **MuJoCo 仿真**：`//sim:armgs_sim --serve`；
- **真机**：`web/bridge.mjs`（部署包 `share/bridge.mjs`）加 `--scene`、`--orbit`、`--plan-defaults` 等参数；它同时负责相机、关节流与 URDF。

`armgs_sim --serve` 启动后，同一端口同时提供：

- 静态上位机 `web/dist/`（`GET /`）；
- Foxglove WebSocket（任意路径升级，子协议 `foxglove.websocket.v1`），供 Lichtblick 3D / 图像面板使用；
- 仿真控制 REST API（`/api/*`），供「轨迹测试」面板使用；
- 机器人模型与网格资源（`/model/*`），供 URDF 渲染使用。

默认端口 `8765`、默认监听 `127.0.0.1`。页面若由本进程托管，控制 API 与页面同源；若页面由 `npm --prefix web run dev`（8090）提供，则「轨迹测试」面板按 `?api=`、`?connect=` 或 `http://<hostname>:8765` 推导 API 地址。真机桥接也默认占用 8765，因此同一端口不要同时运行桥接与仿真服务。

真机桥接在 8765 上提供 WS + REST + 静态页面 + `/model/*`，并可用 `--http-port 8080` 再开一个同样的静态/API 端口，方便沿用原 8080 地址；页面在哪个端口打开，API 就同源在哪个端口。`/api/health` 返回 `{ "ok": true, "service": "armgs_real" }`（仿真为 `armgs_sim`）。

## GET /api/state

返回当前仿真、机器人、规划与采集状态。面板以 300～500 ms 间隔轮询。

下面是一次**点选目标并完成采集**后的实测快照（2026-12-14，`datasets/sim_20261214_154618`，24 视角 / 74 航点）。为便于阅读，`plan.views` 与 `capture.views` 只列第 1 项，实际各 24 项；数值随运行变化。

```json
{
  "server_time_ms": 1790000000000,
  "sim": {
    "mode": "done",
    "stage": "采集完成",
    "message": "已保存 24 个视角 → datasets/sim_20261214_154618",
    "error": "",
    "progress": { "waypoint": 74, "waypoints": 74, "capture": 24, "captures": 24 },
    "sim_time_s": 40.6
  },
  "robot": {
    "model": "AgileX PiPER + AGX Gripper",
    "joint_names": ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
    "joints_rad": [-0.4441, 1.2105, -0.8334, 0.3064, 1.0658, -0.9730],
    "joint_targets_rad": [-0.4441, 1.2105, -0.8334, 0.3064, 1.0658, -0.9730],
    "joint_limits_rad": [[-2.618, 2.168], [0.0, 3.14], [-2.967, 0.0], [-1.745, 1.745], [-1.22, 1.22], [-2.0944, 2.0944]],
    "ee": { "xyz_m": [0.1942, -0.0658, 0.2649], "rpy_rad": [3.1376, 0.3719, -2.7334] },
    "camera": {
      "xyz_m": [0.2701, -0.0222, 0.2248],
      "quat_xyzw": [0.8152, -0.5498, 0.1019, -0.1512],
      "rpy_rad": [-2.7749, 0.0001, -1.1867]
    }
  },
  "calibration": {
    "path": "sim/config/handeye.json",
    "mount": "wrist",
    "matrix": [[0.022513, 0.999732, 0.005344, -0.067663], [-0.999666, 0.022578, -0.012557, 0.009549], [-0.012674, -0.005059, 0.999907, 0.067842], [0.0, 0.0, 0.0, 1.0]]
  },
  "camera": {
    "width": 848, "height": 530,
    "fx": 409.47091166188335, "fy": 409.47091166188335,
    "cx": 424.0, "cy": 265.0, "fovy_deg": 65.82,
    "url": "/api/camera.jpg"
  },
  "target": { "center_m": [0.32086, -0.001745, 0.074465], "object_radius_m": 0.08 },
  "plan": {
    "valid": true,
    "params": {
      "center_m": [0.32086, -0.001745, 0.074465], "radius_m": 0.16, "count": 8,
      "start_deg": 158.0, "sweep_deg": 44.0,
      "elevations_deg": [50.0, 60.0, 70.0], "roll_deg": 0.0
    },
    "views": [
      {
        "index": 1, "azimuth_deg": 158.0, "elevation_deg": 50.0,
        "camera_xyz_m": [0.2255, 0.0368, 0.1970],
        "ee_xyz_m": [0.1328, 0.0614, 0.2051],
        "joints_rad": [0.8141, 1.0272, -0.3994, -0.8483, 0.9217, 1.6673]
      }
    ],
    "waypoint_count": 74, "capture_count": 24, "reachable": true, "error": ""
  },
  "capture": {
    "active": false, "paused": false, "done": true,
    "dataset_dir": "datasets/sim_20261214_154618",
    "captured": 24, "total": 24,
    "views": [
      {
        "index": 1, "file": "images/000.png", "preview_url": "/api/views/1.jpg",
        "azimuth_deg": 158.0, "elevation_deg": 50.0,
        "camera_xyz_m": [0.2255, 0.0368, 0.1973],
        "residual_m": 0.0002364029579506665, "residual_rad": 0.0004303781878646045, "aim_error_px": 0.5813
      }
    ]
  }
}
```


字段说明：

- `sim.mode`：`idle`、`running`、`paused`、`done`、`error`、`homing`。`planning` 仅作为前端兼容值保留，当前后端不返回。
- `sim.stage`：供界面展示的阶段文本，如「等待操作」「移动到首个视角」「沿轨迹移动（视角 3/24）」「等待停稳（视角 3/24）」「保存视角」「采集完成」「已停止」「回零中：观察位」「回零中：先收拢」「回零中：进入观察位」「已回零（观察位）」「手动摆位中」「手动摆位完成」。两段回零时会依次出现收拢与观察位阶段。
- `sim.progress`：当前航点序号（从 0 开始）、航点总数、已拍张数、计划张数；`done` 时 `waypoint == waypoints`、`capture == captures`。
- `robot.joints_rad` / `ee` / `camera` 为 MuJoCo 实际状态；`joint_targets_rad` 为当前 PD 目标。`camera` 使用光学系（+Z 向前）。3D 面板通过 `/joint_states` 用这些关节角驱动 URDF；面板顶部的「当前关节」直接显示 `joints_rad`。
- `calibration.matrix` 为 `T_ee_camera`（相机到末端），`mount=wrist`。
- `plan.valid` 为 false 时 `plan.error` 给出中文原因（IK 不可达、碰撞、参数非法等），此时 `capture_count=0`、`waypoint_count=0`。
- `plan.params` 在规划失败时回显请求参数（或默认值）；`plan.reachable` 与 `plan.valid` 一致。
- `capture.views` 随采集逐个增加；`preview_url` 可直接作为 `<img>` 的 `src`。
- `capture.dataset_dir` 是相对启动时工作目录的路径（通常为仓库根目录）；`--out` 指定绝对路径时返回绝对路径。尚未开始采集时为空串。

## POST /api/command

请求体是 JSON。成功返回 `{ "ok": true, "message": "..." }`（HTTP 200）；失败返回 `{ "ok": false, "error": "..." }`（HTTP 400）。

### 规划轨迹

```json
{
  "cmd": "plan",
  "params": {
    "center_m": [0.32, 0.0, 0.1],
    "radius_m": 0.16,
    "elevations_deg": [50.0, 60.0, 70.0],
    "count": 8,
    "start_deg": 158.0,
    "sweep_deg": 44.0,
    "roll_deg": 0.0
  }
}
```

- `params` 可整体省略；**省略的字段回退到默认规划参数（不是上一次规划值）**，建议每次传完整参数。默认值：`center=[0.32,0,0.1]`、`radius=0.16`、`elevations=[50,60,70]`、`count=8`、`start=158`、`sweep=44`、`roll=0`。
- 规划成功会更新 `/api/state` 的 `plan` 与 3D 轨迹话题；规划是纯离线计算，不移动机械臂。
- 规划会清空当前采集状态（`capture.views`、`dataset_dir` 等）并在磁盘保留旧数据集；运行/暂停/回零中不能重新规划（HTTP 400）。
- 默认参数规划结果为 24 视角 / 74 航点；更宽弧（如 `start=40, sweep=220`）当前会返回 `轨迹不可达或碰撞：IK 未收敛`。仰角默认 50/60/70 是为了让「顶面+桌面」点选出的低中心（z≈0.074）也保持可达；旧 45/57/69 在该中心会报 `视角 10 IK 分支跳变`。
- 参数非法（如 `count<2`、仰角层非递增、`sweep=0`、`radius<=0`）返回 HTTP 400 或 `plan.valid=false`，错误信息可读。

### 开始自动采集

`{ "cmd": "start" }`：先移动到首个视角，再按顺序经过所有航点；在每个拍摄点停稳（约 0.35 s 窗口）后保存 RGB/深度/位姿。若轨迹尚未规划或无效，则按当前参数重新规划。采集目标目录为 `datasets/sim_<UTC时间戳>/`（或 `--out` 指定目录下）。

- 当前位姿到首视角的关节路径碰撞时返回 400，并提示先回零或复位；运行中重复 `start` 返回 400。
- 采集过程中每次落盘后原子更新 `transforms.json`、`manifest.json`、`poses.csv`。

### 暂停 / 继续 / 停止

- `{ "cmd": "pause" }`：下一个安全点暂停运动（仅 `running` 生效；其它状态为空操作）。
- `{ "cmd": "resume" }`：恢复运行（仅 `paused` 生效）。
- `{ "cmd": "stop" }`：停止当前采集，模式回 `idle`、`done=false`；已保存视角与 `transforms.json`/`manifest.json` 保留，不删除数据集。再次 `start` 会新建数据集目录。

### 回零 / 复位 / 手动关节

- `{ "cmd": "home" }`：回零到观察位（`[0.9518,1.1104,-0.5279,-0.7906,1.1288,1.8209]`，场景 `home`）；观察位可完整看到桌面目标。若当前位姿直连观察位会碰撞（常见于 `done` 停在末视角），自动先到收拢位（`retract`，`[0.2,1.1,-1.0,0.3,0.55,-0.2]`）再进观察位，两段都校验路径；均失败才返回 400。运行/暂停中拒绝，需先停止。
- `{ "cmd": "reset" }`：复位 MuJoCo 状态、规划与采集状态（`dataset_dir` 清空，已写出的数据集保留在磁盘），不删除文件；机械臂直接回到观察位（`home`），方便立刻切到「扫描目标」。
- `{ "cmd": "jog", "joints_rad": [q1, q2, q3, q4, q5, q6] }`：平滑移动到指定关节角；仅 `idle` 可用，会校验限位与碰撞。

## 其它接口

| 方法 | 路径 | 说明 |
| --- | --- | --- |
| GET | `/api/camera.jpg` | 当前腕部相机实时画面（`Cache-Control: no-store`）；仿真为 JPEG，真机为 PNG，真机执行期间为最近保存的视角 |
| GET | `/api/views/<n>.jpg` | 第 n 个已保存视角的 JPEG 预览（n 从 1 开始；未保存返回 404） |
| GET | `/api/dataset/transforms.json` | 最近一次采集的 Nerfstudio `transforms.json`（未导出返回 404） |
| GET | `/api/health` | `{ "ok": true, "service": "armgs_sim" | "armgs_real" }` |
| GET | `/model/...` | PiPER / 夹爪 DAE、STL 与合并 `piper.urdf` 资源（带 CORS 响应头） |

## Foxglove WebSocket 话题

连接地址：`ws://<host>:8765/`（任意路径均可升级），子协议 `foxglove.websocket.v1`。

| 话题 | Schema | 说明 |
| --- | --- | --- |
| `/robot_description` | `std_msgs/String` | URDF，网格 URL 按连接 Host 改写为 `http://<host>/model/...` |
| `/joint_states` | `sensor_msgs/JointState` | 6 个关节的实时角度（rad） |
| `/armgs/color` | `foxglove.CompressedImage` | 腕部相机 JPEG（真机桥接为 PNG；点选两种都接受） |
| `/armgs/depth` | `foxglove.RawImage` | `16UC1` 小端，单位毫米，0 无效；与 color/intrinsics/pick 同时间戳 |
| `/armgs/intrinsics` | `foxglove.CameraCalibration` | 针孔内参、无畸变；每个新相机帧与 color 同时间戳重发 |
| `/armgs/pick` | `armgs.PickMetadata` | `mm_per_unit=1`；`wrist` 为 `T_ee_camera` 行主序，`base_camera` 为 `T_base_camera` 列主序；附 `color_us/depth_us/host_us` |
| `/armgs/points` | `foxglove.PointCloud` | 当前视角深度反投影点云（base 系，每 3 像素抽稀，限制 0.05–3 m） |
| `/armgs/plan` | `foxglove.PointCloud` | 计划轨迹采样点（base 系；拍摄点绿色，路径点琥珀色） |
| `/armgs/tf` | `foxglove.FrameTransform` | `base` → `camera` 的实时位姿 |

`/robot_description` 与 `/joint_states` 供 3D 面板显示并驱动 PiPER URDF（ArmGS 的 `JointStateAnimator` 场景扩展写回 link frame；Lichtblick 自带 Urdfs 不会自动写回）；`/armgs/color|depth|intrinsics|pick` 供「扫描目标」点选，是点选能否工作的关键；`/armgs/points`、`/armgs/plan` 叠加显示场景与轨迹；`/armgs/color`、`/armgs/intrinsics` 供图像面板使用。

广播节拍：`/joint_states` 20 Hz（50 ms）；`/armgs/color`、`/armgs/depth`、`/armgs/intrinsics`、`/armgs/pick`、`/armgs/tf` 随新相机帧约 6 Hz 一起发布；`/armgs/points` 约 480 ms；`/armgs/plan` 在规划版本变化时发布，订阅时也会立即补发一次。点云为当前帧而非累积点云，仅用于观察，不作为精度证据。

## 真机后端（armgs_real）的差异

真机桥接实现同样的状态字段与命令，以下行为与仿真不同，面板无需改动：

- **规划**：调用 `gs_orbit` 预览版（纯离线 IK/碰撞检查，不使能、不运动）。若请求的半径/仰角不可达，会依次尝试若干半径/仰角组合，成功后把**生效参数**写回 `plan.params`，响应 `message` 与 `sim.message` 均说明「原参数不可达，已自动调整为…」；中心、张数、起始/扫掠/滚转不变。UI 会采纳生效参数再继续「开始执行」。请求参数本身非法（张数、仰角递增、扫掠等）返回 400，不自动修正。
- **开始执行**：`gs_orbit --execute --auto-start --setup-mode <speed>`。`--auto-start` 先检查当前关节到首点的关节空间路径：桌面/物体碰撞必拒绝；自碰撞只在起始姿态本身已被保守胶囊判为自碰撞时容忍（折叠/收拢位）；关节路径不安全时再检查笛卡尔直线接近，两者都不安全就报错并要求先回零。**PiPER 反馈语义**：`motion_status` 0=到达、1=未到达；关节目标落在舵机死区内时可能停在容差内但标志仍为 1（例如 J4 目标 0.0042 rad 实测 0.000）。`gs_orbit` 以实测关节/位姿误差判断是否到位，并在 `motion_status=1` 时用“关节持续静止约 120 ms”判断是否已停稳：停稳但未到达目标仍继续下一步；停稳且已到首点则允许自动开始；仍在运动则拒绝。`gs_orbit` 以 ≤0.15 rad 步长做关节空间接近，容差 0.03 rad；MoveL 到位判断为平移 ≤2 mm 且旋转 ≤0.015 rad。执行前桥接暂停 `gs_telemetry` 把 G305 让给 `gs_orbit`；**执行期间** `/api/camera.jpg` 返回最近保存的视角（逐个更新），`/armgs/points` 与实时相机暂停，3D 仍通过 `/joint_states` 与 `/armgs/plan` 更新机械臂和轨迹。结束后桥接自动恢复 `gs_telemetry`。数据集目录为 `<captures-dir>/real_YYYYMMDD_HHMMSS`，每视角保存 `session_001/NNN/`（color.ppm、depth.pgm、pose.csv、camera.csv）与根目录 `transforms.json`；`/api/views/<n>.jpg` 与 `/api/dataset/transforms.json` 可访问。
- **暂停/继续**：`pause` 向 `gs_orbit` 发 `SIGUSR1`，`resume` 发 `SIGUSR2`；在下一个安全点生效（通常为下一航点之间或停稳/拍摄等待中），暂停时不会触发 15 秒航点超时；`stop`/`SIGINT` 仍可中断。
- **停止**：`stop` 发 `SIGINT`；`gs_orbit` 停止下发后续目标后退出，已保存视角与 `transforms.json` 保留，模式回 `idle`、`capture.done=false`；再开始会新建目录。
- **回零/复位/点动**：`home` 调 `gs_orbit --home`，目标是场景 `seed_rad` 观察位，直连不安全时经收拢位 `[0.2,1.1,-1.0,0.3,0.55,-0.2]`；回零期间相机继续实时。`jog` 调 `gs_orbit --jog J1..J6`（校验限位与关节路径）。`reset` 先回零，再清空规划与采集状态；已写出的数据集保留。`home`/`jog` 的“就绪”判断同样接受 `motion_status=1` 但关节已停稳的状态，避免上一次目标停在死区后无法回零/摆位。
- **相机/图像**：`/api/camera.jpg`、`/api/views/<n>.jpg` 即使 URL 以 `.jpg` 结尾，真机返回的字节是 PNG（`Content-Type: image/png`），浏览器可直接显示；`/armgs/color` 也是 PNG。相机参数来自 `gs_telemetry` 最新帧；执行/回零期间沿用最后一帧。
- **机器人状态**：`robot.joints_rad` 来自 `piper --joints` 实时反馈；`ee` 与 `camera` 由同一改进 DH 链 FK 得到，`camera = ee · T_ee_camera`；`joint_targets_rad` 与实测相同。
- **规划轨迹**：`/armgs/plan` 为每个航点的相机位置（拍摄点绿色、过渡点琥珀色），规划后约 500 ms 周期重发，新连接的 3D 面板可立即显示；规划失效/复位后发送空点云清除。
- **默认参数**：规划表单初始值来自 `/api/state` 的 `plan.params`；真机默认值由桥接 `--plan-defaults FILE` 提供（仓库示例 `examples/plan_defaults_real.json`），未提供时用与仿真相同的默认值。
