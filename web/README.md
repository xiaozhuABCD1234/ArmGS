# ArmGS 调试上位机

ArmGS 自己的 Web 上位机。界面与数据管线直接复用 [Lichtblick](https://github.com/lichtblick-suite/lichtblick) 的 TypeScript 源码（`third_party/lichtblick` 子模块，固定在 `v1.32.0`），但**不修改 Lichtblick 仓库，也不通过扩展安装**。ArmGS 只负责设备、采集与遥测。

## 组成

| 目录 | 作用 |
| --- | --- |
| `src/app/` | 应用外壳：Provider 栈、连接条、分栏布局、面板宿主 |
| `src/panels/armgs/` | 扫描目标点选面板（`Panel.tsx` 为纯面板，`index.tsx` 为 Lichtblick 适配层） |
| `src/panels/sim/` | MuJoCo 仿真控制面板（规划参数、开始/暂停/继续/停止/回零/点动、实时相机、已拍视角与残差） |
| `src/panels/threeD.tsx` | 托管 Lichtblick 的 3D 与图像面板 |
| `src/shims/` | 浏览器缺失的 Node 全局量替身（`Buffer`、`process`、`React`） |
| `bridge.mjs` | Foxglove WebSocket 遥测桥接，录制 MCAP |
| `build.mjs` | esbuild 构建，负责源码别名、资源 loader 与 Node 内置模块替身 |

## 相对于 Lichtblick 的改动点

复用的是源码，不是发布包（`@lichtblick/suite-base` 未发布到 npm）。关键约定：

- `@lichtblick/suite-base/*` 别名指向子模块的 `src`，其余 workspace 包指向各自包目录。
- Lichtblick 的 webpack 配置用 `ProvidePlugin` 注入 `React`、`Buffer`、`process`、`setImmediate`，用 `DefinePlugin` 注入 `ReactNull`、`API_URL` 等，这里分别用 esbuild 的 `inject` 与 `define` 复现。
- 面板工具栏依赖 mosaic 的上下文，`src/app/MosaicCompat.tsx` 提供最小替身，布局仍由 ArmGS 自己管理，因此不需要引入整套 mosaic 布局系统。
- 面板目录（`PanelCatalogProvider`）会把 monaco、leaflet、cytoscape 等全部内置面板拖进构建，这里不引入。
- `build.mjs` 会在构建期改写两处上游源码文本，命中失败会直接报错：
  - `FoxgloveWebSocketPlayer/WorkerSocketAdapter.ts` 里 `new Worker(new URL("./worker", …))` 改成固定产物路径。
  - `ThreeDeeRender/renderables/Images/ImageRenderable.ts` 在替换贴图前补一次 `ImageBitmap.close()`。上游在帧尺寸不变时直接 `canvasTexture.image = decodedImage`，旧位图永远不会 `close()`，Firefox 会把它们继续留在图像缓存里，长时间显示彩色图后上位机内存会一直涨（实测到数 GB）。

## 构建与运行

需要 Node.js 22。首次拉取子模块：

```sh
git submodule update --init third_party/lichtblick
```

然后在 `web/` 下安装依赖并构建：

```sh
npm ci
npm run build        # 产物在 dist/，含单文件桥接 dist/bridge.mjs
npm run dev          # 监听模式，http://127.0.0.1:8090
npm run typecheck    # 只检查本项目源码
npm test             # 桥接与面板测试
```

`npm ci` 会通过 `postinstall` 在子模块目录下建立指向本项目 `node_modules` 的软链接，这样 TypeScript 与 esbuild 才能按标准 Node 规则解析 Lichtblick 源码里的裸导入。

桥接程序与之前一致：

```sh
npm start -- --calibration ../captures/calib/handeye.json --can can0 [--host 0.0.0.0] --record pick.mcap
```

打开上位机后，顶部填入桥接地址（默认 `ws://127.0.0.1:8765`）并连接。

## 面板

- **3D**：Lichtblick 原生 3D 渲染，用于查看点云、TF、网格与规划轨迹。默认显示桥接从对齐深度反投影出的基座系点云；相机彩色图平面默认关闭，可在面板设置中重新打开，此时 `planarProjectionFactor` 已设为 1，避免 Lichtblick 默认球面投影把画面显示成曲面。3D 默认取景对准基座前方约 0.22 米、高约 0.20 米处（相机距离 1.45），使用深色背景与 headlight 光照，并关闭 TF 标签、缩小坐标轴。仿真服务还会默认显示 URDF、规划轨迹与 `/robot_description`。
- **图像**：同一渲染内核的图像模式。
- **扫描目标**：ArmGS 点选面板。首个有效点击冻结当前帧；顶面模式依次点击物体顶面中心与旁边桌面，表面模式点一次；核对基座坐标后下载 `target.json`。右键、Esc 或拖动回放时间轴都会清空选择。
- **仿真**：对接 `sim/` 的 MuJoCo 仿真服务。通过 `GET /api/state` 轮询状态、`POST /api/command` 发送规划/开始/暂停/继续/停止/回零/复位/点动，直接拉取 `/api/camera.jpg` 与 `/api/views/<n>.jpg` 显示实时相机和已拍缩略图，并展示规划可达性、残差与数据集路径。它**不走桥接**，需要 `armgs_sim --serve` 同时提供 `web/dist`、REST 与 Foxglove WS；若页面由 `npm run dev`（8090）提供，面板按 `?api=`、`?connect=` 或 `http://<hostname>:8765` 推导后端地址。真机桥接模式下该面板会显示未连接，请切到「扫描目标」。

## 部署到设备

上位机是纯静态资源，`//deploy:armgs` 会把它打进发布包的 `share/web/`；桥接会打包成 `share/bridge.mjs`，运行时不需要安装 npm 依赖：

```sh
cd /home/xiaozhu/Projects/ArmGS
npm --prefix web ci
npm --prefix web run build
bazel build --config=jetson //deploy:armgs
```

打包目标只收集已有的 `web/dist/`（剔除 sourcemap 与 map 文件，桥接单文件单独放到 `share/bridge.mjs`），**不会替你编译前端**。`dist/` 不纳入版本控制，所以每次改完上位机或桥接都要先 `npm run build`。缺少 `dist/bridge.mjs` 时打包会直接报错，不会生成缺少桥接的发布包。

设备上解压后：

```sh
cd armgs-0.0.1
printf ".js:application/javascript\n.wasm:application/wasm\n.css:text/css\n" > httpd.conf
busybox httpd -p 8080 -c "$PWD/httpd.conf" -h "$PWD/share/web"

# 另一个终端
node share/bridge.mjs --calibration ~/captures/calib/handeye.json \
  --capture "$PWD/bin/gs_telemetry" --can can0 --host 0.0.0.0
```

浏览器访问 `http://设备地址:8080/`，在顶部填入 `ws://设备地址:8765` 后连接。

注意事项：

- **必须以 `share/web/` 为站点根**。`wasm/` 下的解码器以 `/wasm/...` 绝对路径请求，挂到子路径会 404。
- **不能用 `file://` 打开**。页面是 ES module，浏览器会按跨域策略拦截。
- 桥接无认证无加密，`--host 0.0.0.0` 仅限可信网络。

## 话题

| 话题 | Schema | 来源 |
| --- | --- | --- |
| /armgs/color | foxglove.CompressedImage | 桥接 / 仿真 |
| /armgs/depth | foxglove.RawImage，16UC1 | 桥接 |
| /armgs/intrinsics | foxglove.CameraCalibration | 桥接 / 仿真 |
| /armgs/tf | foxglove.FrameTransform，base 到 camera | 桥接 / 仿真 |
| /armgs/points | foxglove.PointCloud，基座系 XYZ + RGBA。桥接按 2 像素抽稀、每 2 帧发布一次，深度限制 0.05–3 米；仿真发布当前视角点云 | 桥接 / 仿真 |
| /armgs/pick | armgs.PickMetadata，深度比例、原始时间、标定矩阵和光学坐标到基座的矩阵 | 桥接 |
| /robot_description | std_msgs/String，可选；仿真按连接 Host 把网格 URL 改写为 `http://<host>/model/...` | 桥接 / 仿真 |
| /joint_states | sensor_msgs/JointState，6 关节弧度 | 仿真 |
| /armgs/plan | foxglove.PointCloud，规划轨迹采样点（拍摄点绿色、路径点琥珀色） | 仿真 |

只有图像、深度、内参和点选元数据具有相同的桥接时间戳时才允许点选。按针孔模型近似，未校正畸变；中心像素无效或 5×5 邻域一致性不足时拒绝点选。

仿真服务的 REST、WebSocket 与静态站点同占 8765 端口；真机桥接也默认使用 8765，因此同一端口不要同时启动两者。仿真接口字段见 [sim/docs/api.md](../sim/docs/api.md)。

## 连续预览内存回归

点选面板在同一块二维画布上显示 PNG。每次绘制后关闭 ImageBitmap，解码期间只保留最新待显示帧。点选使用画布当前显示帧对应的深度和位姿。冻结期间停止解码，恢复时跳到最新帧。Lichtblick 的原生 3D 和图像面板仍由上游渲染。

- 运行 `npm test` 验证连续换帧、冻结、时间跳转、解码积压和卸载时的资源释放。
- 在浏览器任务管理器中观察该标签页的内存占用。仅看 JavaScript 堆会遗漏浏览器图片缓存和解码资源。
- 使用实际持续变化的 RGB-D 数据进行测试，避免只用 `--view` 重复同一张图片。先打开扫描目标面板连续播放至少两分钟，再点选冻结、Esc 恢复并来回切换图像面板，检查内存是否随帧数持续增长。
