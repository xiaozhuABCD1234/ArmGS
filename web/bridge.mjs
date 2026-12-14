import { spawn, execFile } from "node:child_process";
import { promisify, parseArgs } from "node:util";
import { readFile, open, stat } from "node:fs/promises";
import { existsSync } from "node:fs";
import { once } from "node:events";
import { createInterface } from "node:readline";
import { dirname, extname, join, resolve, sep } from "node:path";
import { createServer } from "node:http";
import { decodeIter } from "cbor-x";
import { encode } from "fast-png";
import { fileURLToPath } from "node:url";
import { setTimeout as delay } from "node:timers/promises";
import { parse } from "csv-parse/sync";
import { mat4, quat, glMatrix } from "gl-matrix";
import protocol from "@foxglove/ws-protocol";
const { FoxgloveServer } = protocol;
import schemas from "@foxglove/schemas/jsonschema.js";
import { WebSocketServer } from "ws";
import { McapWriter } from "@mcap/core";
import { FileHandleWritable } from "@mcap/nodejs";
import { BackendError, createRealBackend } from "./realBackend.mjs";

glMatrix.setMatrixArrayType(Float64Array);
const exec = promisify(execFile);
const { values: opts } = parseArgs({
  options: {
    calibration: { type: "string" },
    view: { type: "string" },
    can: { type: "string", default: "can0" },
    capture: {
      type: "string",
      default: fileURLToPath(
        new URL("../bazel-bin/gs_telemetry", import.meta.url),
      ),
    },
    record: { type: "string" },
    urdf: { type: "string" },
    "mesh-base": { type: "string" },
    joints: { type: "string" },
    "no-joints": { type: "boolean" },
    "no-camera": { type: "boolean" },
    fps: { type: "string", default: "4" },
    "camera-fps": { type: "string", default: "15" },
    scene: { type: "string" },
    orbit: { type: "string" },
    "plan-defaults": { type: "string" },
    "captures-dir": { type: "string", default: "captures" },
    speed: { type: "string", default: "10" },
    "web-dir": { type: "string" },
    "http-port": { type: "string", default: "0" },
    port: { type: "string", default: "8765" },
    host: { type: "string", default: "127.0.0.1" },
    once: { type: "boolean" },
    help: { type: "boolean" },
  },
});
if (opts.help || !opts.calibration || (opts.once && !opts.record)) {
  console.log(
    "node bridge.mjs --calibration FILE [--view DIR | --capture BIN --can can0] [--urdf FILE] [--mesh-base URL] [--joints BIN] [--no-camera] [--fps 4] [--host 127.0.0.1] [--port 8765] [--record FILE.mcap [--once]] [--scene FILE --orbit BIN --plan-defaults FILE --captures-dir DIR --speed 10 --web-dir DIR --http-port 8080]",
  );
  process.exit(opts.help ? 0 : 2);
}
if (opts["no-camera"] && (opts.view || opts.once)) throw Error("--no-camera 不能与 --view/--once 同用");
const cal = JSON.parse(await readFile(opts.calibration, "utf8"));
if (
  cal.schema !== "armgs.handeye/1" ||
  cal.mount !== "wrist" ||
  cal.parent_frame !== "ee" ||
  cal.child_frame !== "camera" ||
  cal.units !== "m" ||
  cal.row_major !== true ||
  cal.matrix?.length !== 4 ||
  !cal.matrix.every((r) => r.length === 4 && r.every(Number.isFinite))
)
  throw Error("Expected wrist calibration in metres");
const wrist = mat4.transpose(mat4.create(), cal.matrix.flat());
const urdfRaw = opts.urdf ? await readFile(opts.urdf, "utf8") : undefined;
// 真机 3D 需要把 URDF 里的 package:// 网格路径换成浏览器可访问的 URL。
// 未指定 --mesh-base 时保持原文（测试或仅显示连杆时可用）。
const meshBase = opts["mesh-base"];
const urdf =
  urdfRaw === undefined
    ? undefined
    : meshBase === undefined
      ? urdfRaw
      : urdfRaw.replaceAll(
          "package://agx_arm_description/agx_arm_urdf/",
          meshBase.endsWith("/") ? meshBase : meshBase + "/",
        );
// /joint_states 的关节反馈进程：默认找采集二进制同目录的 piper，
// 可用 --joints 指定或 --no-joints 关闭。--once 只记一帧，不启动。
const jointsBin =
  opts.once || opts["no-joints"]
    ? undefined
    : (opts.joints ??
      (existsSync(join(dirname(opts.capture), "piper"))
        ? join(dirname(opts.capture), "piper")
        : undefined));
// --no-camera：只发布 URDF 与关节状态。真机执行 gs_orbit --execute 时相机归它独占，
// 用这个模式让 3D 机械臂仍能实时跟关节运动；点云与彩色图此时不可用。
const useCamera = !opts["no-camera"];
if (!useCamera && !jointsBin) throw Error("--no-camera 需要 --joints 或采集二进制旁有 piper");
// 真机控制后端：与 MuJoCo 后端相同的 REST 协议；需要 --scene 才能规划。
const scenePath = opts.scene ? resolve(opts.scene) : undefined;
const scene = scenePath ? JSON.parse(await readFile(scenePath, "utf8")) : undefined;
const planDefaults = opts["plan-defaults"]
  ? JSON.parse(await readFile(resolve(opts["plan-defaults"]), "utf8"))
  : undefined;
const orbitBin =
  opts.orbit ??
  (existsSync(join(dirname(opts.capture), "gs_orbit")) ? join(dirname(opts.capture), "gs_orbit") : undefined);
const bridgeDir = dirname(fileURLToPath(import.meta.url));
const webDir = (() => {
  if (opts["web-dir"]) return resolve(opts["web-dir"]);
  for (const candidate of [join(bridgeDir, "web"), join(bridgeDir, "dist")]) {
    if (existsSync(candidate)) return candidate;
  }
  return undefined;
})();
const extraHttpPort = Number(opts["http-port"] ?? 0);
const speedPercent = Math.min(100, Math.max(1, Number(opts.speed) || 10));

const JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"];
// 真机 30 fps 采集 + PNG 编码 + 点云 base64 会吃满 Jetson 的一个核，
// 浏览器观看时还会通过管道反压让 gs_telemetry 丢帧超时。预览默认降到 4 fps；
// PNG 用 level 0（不压缩）换 CPU：NX 上 848x530 约 38 ms，level 1 要 146 ms。
// 点云每 2 帧一次。--fps 0 关闭限速。
const requestedFps = Number(opts.fps);
const frameIntervalMs = Number.isFinite(requestedFps) && requestedFps > 0 ? 1000 / requestedFps : 0;
const custom = {
  title: "armgs.PickMetadata",
  type: "object",
  properties: {
    timestamp: schemas.RawImage.properties.timestamp,
    mm_per_unit: { type: "number" },
    wrist: { type: "array", items: { type: "number" } },
    base_camera: { type: "array", items: { type: "number" } },
    color_us: { type: "integer" },
    depth_us: { type: "integer" },
    host_us: { type: "integer" },
  },
};
const topics = {
  ...(useCamera
    ? {
        "/armgs/color": schemas.CompressedImage,
        "/armgs/depth": schemas.RawImage,
        "/armgs/intrinsics": schemas.CameraCalibration,
        "/armgs/pick": custom,
        "/armgs/tf": schemas.FrameTransform,
        "/armgs/points": schemas.PointCloud,
      }
    : {}),
  ...(jointsBin
    ? {
        "/joint_states": {
          title: "sensor_msgs/JointState",
          type: "object",
          properties: {
            timestamp: schemas.RawImage.properties.timestamp,
            name: { type: "array", items: { type: "string" } },
            position: { type: "array", items: { type: "number" } },
            velocity: { type: "array", items: { type: "number" } },
            effort: { type: "array", items: { type: "number" } },
          },
        },
      }
    : {}),
  ...(urdf
    ? {
        "/robot_description": {
          title: "std_msgs/String",
          type: "object",
          properties: { data: { type: "string" } },
        },
      }
    : {}),
  ...(scenePath ? { "/armgs/plan": schemas.PointCloud } : {}),
};
async function row(path) {
  const records = parse(await readFile(path), { columns: true, cast: true });
  if (records.length !== 1) throw Error("Expected one row: " + path);
  return records[0];
}
async function convert(path, args) {
  const { stdout } = await exec(
    "ffmpeg",
    [
      "-loglevel",
      "error",
      "-nostdin",
      "-i",
      path,
      "-frames:v",
      "1",
      ...args,
      "pipe:1",
    ],
    { encoding: "buffer", maxBuffer: 32 * 1024 * 1024 },
  );
  return stdout;
}
async function snapshot(dir) {
  const [c, p, color, depth] = await Promise.all([
    row(join(dir, "camera.csv")),
    row(join(dir, "pose.csv")),
    convert(join(dir, "color.ppm"), ["-pix_fmt", "rgb24", "-f", "rawvideo"]),
    convert(join(dir, "depth.pgm"), ["-pix_fmt", "gray16le", "-f", "rawvideo"]),
  ]);
  return messages(c, p, color, depth);
}
// CBOR 的 uint64 会被解码成 BigInt（例如设备时钟的微秒时间戳），
// 统一转成 number 后再校验和运算。这些值都小于 2^53，转换是精确的。
const num = (v) => (typeof v === "bigint" ? Number(v) : v);
// 点云按 2 像素抽稀、每 2 帧发布一次。848×530 时约 10 万点，
// 桌面和物体轮廓足够连续，又不会让 JSON/base64 编码和局域网带宽成为瓶颈。
const POINT_STRIDE = 2;
const POINT_EVERY = 2;
const FIELD_FLOAT32 = 7; // foxglove.NumericType.FLOAT32
const FIELD_UINT8 = 1; // foxglove.NumericType.UINT8
// 桌面扫描的有效深度只有几十厘米到几米，更远的点基本是无效深度噪声，
// 放进点云会把 3D 视野拉得很大，直接丢弃。
const MIN_DEPTH_M = 0.05;
const MAX_DEPTH_M = 3;
const POINT_FIELDS = [
  { name: "x", offset: 0, type: FIELD_FLOAT32 },
  { name: "y", offset: 4, type: FIELD_FLOAT32 },
  { name: "z", offset: 8, type: FIELD_FLOAT32 },
  { name: "red", offset: 12, type: FIELD_UINT8 },
  { name: "green", offset: 13, type: FIELD_UINT8 },
  { name: "blue", offset: 14, type: FIELD_UINT8 },
  { name: "alpha", offset: 15, type: FIELD_UINT8 },
];
// 每个点 16 字节：xyz 为 float32，颜色为 RGBA 四字节。
const POINT_BYTES = 16;

/** 把对齐后的深度图反投影到基座坐标系，供 3D 面板直接显示。 */
function pointCloud(c, depth, rgb, base) {
  const { width, height, fx, fy, cx, cy, mm_per_unit } = c;
  const data = Buffer.allocUnsafe(
    Math.ceil(width / POINT_STRIDE) * Math.ceil(height / POINT_STRIDE) * POINT_BYTES,
  );
  let offset = 0;
  for (let v = 0; v < height; v += POINT_STRIDE) {
    for (let u = 0; u < width; u += POINT_STRIDE) {
      const i = v * width + u;
      const d = depth.readUInt16LE(i * 2);
      if (d === 0 || d === 65535) continue;
      const z = (d * mm_per_unit) / 1000;
      if (z < MIN_DEPTH_M || z > MAX_DEPTH_M) continue;
      const x = ((u - cx) * z) / fx;
      const y = ((v - cy) * z) / fy;
      data.writeFloatLE(base[0] * x + base[4] * y + base[8] * z + base[12], offset);
      data.writeFloatLE(base[1] * x + base[5] * y + base[9] * z + base[13], offset + 4);
      data.writeFloatLE(base[2] * x + base[6] * y + base[10] * z + base[14], offset + 8);
      const pixel = i * 3;
      data[offset + 12] = rgb[pixel];
      data[offset + 13] = rgb[pixel + 1];
      data[offset + 14] = rgb[pixel + 2];
      data[offset + 15] = 255;
      offset += POINT_BYTES;
    }
  }
  return {
    frame_id: "base",
    pose: {
      position: { x: 0, y: 0, z: 0 },
      orientation: { x: 0, y: 0, z: 0, w: 1 },
    },
    point_stride: POINT_BYTES,
    fields: POINT_FIELDS,
    data: data.subarray(0, offset).toString("base64"),
  };
}
function messages(c, p, rgb, depth, includePoints = true) {
  const {
    width,
    height,
    fx,
    fy,
    cx,
    cy,
    mm_per_unit,
    color_us: colorUs,
    depth_us: depthUs,
  } = c;
  const { x_m, y_m, z_m, rx_rad, ry_rad, rz_rad, host_us: hostUs } = p;
  const color_us = num(colorUs);
  const depth_us = num(depthUs);
  const host_us = num(hostUs);
  if (
    ![
      width,
      height,
      fx,
      fy,
      cx,
      cy,
      mm_per_unit,
      x_m,
      y_m,
      z_m,
      rx_rad,
      ry_rad,
      rz_rad,
      host_us,
      color_us,
      depth_us,
    ].every(Number.isFinite) ||
    Math.min(width, height, fx, fy, mm_per_unit) <= 0 ||
    depth.length !== width * height * 2 ||
    rgb.length !== width * height * 3
  )
    throw Error("Invalid RGB-D view");
  const q = quat.fromEuler(
    quat.create(),
    ...[rx_rad, ry_rad, rz_rad].map((v) => (v * 180) / Math.PI),
    "zyx",
  );
  const ee = mat4.fromRotationTranslation(mat4.create(), q, [x_m, y_m, z_m]);
  const base = mat4.multiply(mat4.create(), ee, wrist);
  const [x, y, z, w] = mat4.getRotation(quat.create(), base);
  const png = encode(
    { width, height, data: rgb, channels: 3, depth: 8 },
    { zlib: { level: 0 } },
  );
  return {
    "/armgs/color": { format: "png", data: Buffer.from(png).toString("base64") },
    "/armgs/depth": {
      width,
      height,
      step: width * 2,
      encoding: "16UC1",
      data: depth.toString("base64"),
    },
    "/armgs/intrinsics": {
      width,
      height,
      distortion_model: "plumb_bob",
      D: [0, 0, 0, 0, 0],
      K: [fx, 0, cx, 0, fy, cy, 0, 0, 1],
      R: [1, 0, 0, 0, 1, 0, 0, 0, 1],
      P: [fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0],
    },
    "/armgs/pick": {
      mm_per_unit,
      wrist: cal.matrix.flat(),
      base_camera: Array.from(base),
      color_us,
      depth_us,
      host_us,
    },
    "/armgs/tf": {
      parent_frame_id: "base",
      child_frame_id: "camera",
      translation: { x: base[12], y: base[13], z: base[14] },
      rotation: { x, y, z, w },
    },
    ...(includePoints
      ? { "/armgs/points": pointCloud(c, depth, rgb, base) }
      : {}),
    ...(urdf ? { "/robot_description": { data: urdf } } : {}),
  };
}
let child, jointChild;
// 真机控制后端与 REST 状态共享的最新反馈/预览；相机在执行期间会被暂停让给 gs_orbit。
let latestJoints;
let latestCamera;
let lastPreviewPng;
let cameraPaused = false;
/**
 * 采集进程遇到偶发失败会自己退出（CAN 反馈缺失、首帧未对齐等）。
 * 这里把它看护起来：只要不是主动停止，就重启并继续输出，
 * 让上位机的数据流不会因为一次瞬时故障中断。
 */
async function* live() {
  let failures = 0;
  while (!stop) {
    if (cameraPaused) {
      await delay(150);
      continue;
    }
    child = spawn(opts.capture, ["--can", opts.can, "--fps", opts["camera-fps"]], {
      stdio: ["ignore", "pipe", "inherit"],
    });
    let failure;
    child.on("error", (err) => {
      failure = err;
    });
    try {
      for await (const { camera, pose, rgb, depth } of decodeIter(child.stdout, {
        mapsAsObjects: true,
      })) {
        if (cameraPaused) break;
        failures = 0;
        // 编码留给主循环在限速之后做，丢弃的帧不编码 PNG 和点云。
        yield {
          camera,
          pose,
          rgb: Buffer.from(rgb),
          depth: Buffer.from(depth),
        };
      }
    } catch (err) {
      // 采集进程被中断时最后一条 CBOR 可能不完整，按「流中断」处理并重启。
      if (stop) return;
      if (!cameraPaused) console.error("采集流中断:", err?.message ?? err);
    }
    if (stop) return;
    if (cameraPaused) {
      await delay(150);
      continue;
    }
    if (failure) throw failure;
    if (++failures > 5) throw Error("Telemetry source keeps stopping");
    console.error("采集进程退出，1 秒后重启");
    await delay(1000);
  }
}
/**
 * 关节反馈独立于相机：机械臂运动时 gs_telemetry 会按“非静止”丢弃 RGB-D 帧，
 * 不能靠相机帧顺带更新 3D 姿态，否则执行轨迹时机械臂会在 3D 里停住。
 */
async function* liveJoints() {
  let failures = 0;
  while (!stop) {
    jointChild = spawn(jointsBin, ["--joints", opts.can], {
      stdio: ["ignore", "pipe", "inherit"],
    });
    let failure;
    jointChild.on("error", (err) => {
      failure = err;
    });
    try {
      const lines = createInterface({ input: jointChild.stdout });
      for await (const line of lines) {
        if (stop) return;
        let sample;
        try {
          sample = JSON.parse(line);
        } catch {
          continue;
        }
        const q = sample?.joints;
        if (!Array.isArray(q) || q.length !== 6 || !q.every(Number.isFinite)) continue;
        failures = 0;
        yield q;
      }
    } catch (err) {
      if (stop) return;
      console.error("关节流中断:", err?.message ?? err);
    }
    if (stop) return;
    if (failure) throw failure;
    if (++failures > 5) throw Error("Joint feedback keeps stopping");
    console.error("关节反馈进程退出，1 秒后重启");
    await delay(1000);
  }
}
const source = useCamera ? live() : undefined;
const session = { name: "ArmGS", sessionId: new Date().toISOString() };
const negotiator = new FoxgloveServer(session);
const clients = new Map();
const file = opts.record && (await open(opts.record, "wx"));
const writer =
  file && new McapWriter({ writable: new FileHandleWritable(file) });
const channels = new Map();
let ws,
  httpServer,
  extraHttpServer,
  periodicTask,
  stop = false,
  started = false;
let recordSequence = 0;
let recordChain = Promise.resolve();
let jointsTask;
/** MCAP 写入串行化：RGB-D 主循环与 20 Hz 关节流可能同时调用 writer。 */
function record(topic, time, data) {
  if (!writer) return;
  const { channelId } = channels.get(topic);
  const sequence = recordSequence++;
  recordChain = recordChain
    .then(() =>
      writer.addMessage({ channelId, sequence, logTime: time, publishTime: time, data }),
    )
    .catch((err) => console.error("MCAP 写入失败:", err?.message ?? err));
}
/** 当前能接收大帧的观看者；慢客户端跳过整组帧，避免拖垮桥接。 */
function readyPeers() {
  const ready = [];
  for (const [client, peer] of clients) {
    if (client.readyState === client.OPEN && client.bufferedAmount < 1024 * 1024) {
      ready.push(peer);
    }
  }
  return ready;
}
/** 等采集/关节子进程真正退出再让桥接退出，避免重启时相机仍被旧进程占用。 */
async function stopChild(proc) {
  if (!proc || proc.exitCode !== null || proc.signalCode !== null) return;
  const exited = once(proc, "exit");
  proc.kill();
  await Promise.race([exited, delay(3000)]);
}
/** 暂停相机采集，把 G305 让给 gs_orbit --execute；等子进程退出并留出释放时间。 */
async function pauseCamera() {
  if (cameraPaused) return;
  cameraPaused = true;
  const proc = child;
  if (proc && proc.exitCode === null && proc.signalCode === null) {
    const exited = once(proc, "exit");
    proc.kill("SIGTERM");
    await Promise.race([exited, delay(3000)]);
    if (proc.exitCode === null && proc.signalCode === null) {
      const killed = once(proc, "exit");
      proc.kill("SIGKILL");
      await Promise.race([killed, delay(1000)]);
    }
  }
  await delay(300);
}
async function resumeCamera() {
  cameraPaused = false;
}
/** 真机控制后端：与 MuJoCo 后端同协议；--scene 缺省时规划会返回明确错误。 */
const backend = createRealBackend({
  orbitBin,
  calibrationPath: opts.calibration,
  calibration: cal,
  scenePath,
  scene,
  can: opts.can,
  capturesDir: opts["captures-dir"],
  speedPercent,
  planDefaults,
  hooks: {
    getJoints: () => latestJoints,
    getCamera: () => latestCamera,
    setPreviewPng: (png) => {
      lastPreviewPng = png;
    },
    pauseCamera,
    resumeCamera,
  },
  log: (...args) => console.error("[real]", ...args),
});
const CORS = {
  "Access-Control-Allow-Origin": "*",
  "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
  "Access-Control-Allow-Headers": "Content-Type, Accept",
};
const MIME = {
  ".html": "text/html; charset=utf-8",
  ".js": "application/javascript",
  ".mjs": "application/javascript",
  ".css": "text/css",
  ".json": "application/json",
  ".wasm": "application/wasm",
  ".png": "image/png",
  ".jpg": "image/jpeg",
  ".jpeg": "image/jpeg",
  ".svg": "image/svg+xml",
  ".ico": "image/x-icon",
  ".dae": "model/vnd.collada+xml",
  ".stl": "model/stl",
  ".urdf": "application/xml",
  ".xml": "application/xml",
  ".map": "application/json",
  ".woff": "font/woff",
  ".woff2": "font/woff2",
  ".ttf": "font/ttf",
  ".txt": "text/plain; charset=utf-8",
};
function sendJson(res, status, payload, extra = {}) {
  const body = Buffer.from(JSON.stringify(payload));
  res.writeHead(status, {
    ...CORS,
    "Content-Type": "application/json; charset=utf-8",
    "Content-Length": body.length,
    "Cache-Control": "no-store",
    ...extra,
  });
  res.end(body);
}
async function serveStatic(res, pathname) {
  if (!webDir) return false;
  const rel = pathname === "/" || pathname === "" ? "/index.html" : pathname;
  const file = resolve(webDir, "." + rel);
  if (file !== webDir && !file.startsWith(webDir + sep)) return false;
  let info;
  try {
    info = await stat(file);
  } catch {
    return false;
  }
  if (!info.isFile()) return false;
  const data = await readFile(file);
  res.writeHead(200, {
    ...CORS,
    "Content-Type": MIME[extname(file).toLowerCase()] ?? "application/octet-stream",
    "Content-Length": data.length,
    "Cache-Control": "no-cache",
  });
  res.end(data);
  return true;
}
async function handleHttp(req, res) {
  if (req.method === "OPTIONS") {
    res.writeHead(204, CORS);
    res.end();
    return;
  }
  let pathname;
  try {
    pathname = decodeURIComponent(new URL(req.url ?? "/", "http://localhost").pathname);
  } catch {
    sendJson(res, 400, { ok: false, error: "非法 URL" });
    return;
  }
  try {
    if (pathname === "/api/health" && req.method === "GET") {
      sendJson(res, 200, { ok: true, service: "armgs_real", mujoco: null });
      return;
    }
    if (pathname === "/api/state" && req.method === "GET") {
      sendJson(res, 200, backend.state());
      return;
    }
    if (pathname === "/api/camera.jpg" && req.method === "GET") {
      if (!lastPreviewPng) {
        sendJson(res, 404, { ok: false, error: "暂无相机画面" });
        return;
      }
      res.writeHead(200, {
        ...CORS,
        "Content-Type": "image/png",
        "Content-Length": lastPreviewPng.length,
        "Cache-Control": "no-store",
      });
      res.end(lastPreviewPng);
      return;
    }
    const viewMatch = /^\/api\/views\/(\d+)\.(?:jpg|png)$/.exec(pathname);
    if (viewMatch && req.method === "GET") {
      const png = await backend.viewPreview(Number(viewMatch[1]));
      if (!png) {
        sendJson(res, 404, { ok: false, error: "视角尚未保存" });
        return;
      }
      res.writeHead(200, {
        ...CORS,
        "Content-Type": "image/png",
        "Content-Length": png.length,
        "Cache-Control": "no-store",
      });
      res.end(png);
      return;
    }
    if (pathname === "/api/dataset/transforms.json" && req.method === "GET") {
      const data = await backend.transforms();
      if (!data) {
        sendJson(res, 404, { ok: false, error: "尚未生成 transforms.json" });
        return;
      }
      res.writeHead(200, {
        ...CORS,
        "Content-Type": "application/json; charset=utf-8",
        "Content-Length": data.length,
        "Cache-Control": "no-store",
      });
      res.end(data);
      return;
    }
    if (pathname === "/api/command" && req.method === "POST") {
      let raw = "";
      for await (const chunk of req) {
        raw += chunk;
        if (raw.length > 2_000_000) {
          sendJson(res, 413, { ok: false, error: "请求体过大" });
          return;
        }
      }
      let body;
      try {
        body = JSON.parse(raw === "" ? "{}" : raw);
      } catch {
        sendJson(res, 400, { ok: false, error: "请求不是有效 JSON" });
        return;
      }
      try {
        const result = await backend.command(body);
        sendJson(res, 200, { ok: true, message: result?.message ?? "" });
      } catch (err) {
        if (err instanceof BackendError) {
          sendJson(res, err.status ?? 400, { ok: false, error: err.message, message: err.message });
        } else {
          console.error("控制命令失败:", err?.stack ?? err);
          sendJson(res, 500, { ok: false, error: err?.message ?? String(err) });
        }
      }
      return;
    }
    if (pathname.startsWith("/api/")) {
      sendJson(res, 404, { ok: false, error: "未知接口 " + pathname });
      return;
    }
    if ((req.method === "GET" || req.method === "HEAD") && (await serveStatic(res, pathname))) return;
    if (pathname === "/" && req.method === "GET") {
      res.writeHead(200, { ...CORS, "Content-Type": "text/plain; charset=utf-8" });
      res.end("ArmGS 真机桥接：未配置 --web-dir，或页面由其他静态服务器托管。");
      return;
    }
    sendJson(res, 404, { ok: false, error: "未找到 " + pathname });
  } catch (err) {
    console.error("HTTP 处理失败:", err?.stack ?? err);
    if (!res.headersSent) sendJson(res, 500, { ok: false, error: err?.message ?? String(err) });
    else res.end();
  }
}

process.on("SIGINT", () => {
  stop = true;
  child?.kill();
  jointChild?.kill();
});
process.on("SIGTERM", () => {
  stop = true;
  child?.kill();
  jointChild?.kill();
});
try {
  if (writer) {
    await writer.start({ profile: "", library: "ArmGS" });
    started = true;
  }
  for (const [topic, schema] of Object.entries(topics)) {
    const name = schema.title,
      text = JSON.stringify(schema);
    const description = {
      topic,
      schemaName: name,
      schema: text,
      encoding: "json",
      schemaEncoding: "jsonschema",
    };
    let channelId;
    if (writer) {
      const schemaId = await writer.registerSchema({
        name,
        encoding: "jsonschema",
        data: Buffer.from(text),
      });
      channelId = await writer.registerChannel({
        topic,
        schemaId,
        messageEncoding: "json",
        metadata: new Map(),
      });
    }
    channels.set(topic, { description, channelId });
  }
  if (!opts.once) {
    const handler = (req, res) => {
      void handleHttp(req, res);
    };
    httpServer = createServer(handler);
    ws = new WebSocketServer({
      server: httpServer,
      handleProtocols: (p) => negotiator.handleProtocols(p),
    });
    // Each protocol instance owns one client's subscriptions and outgoing queue.
    ws.on("connection", (client, req) => {
      const server = new FoxgloveServer(session);
      server.on("error", console.error);
      const ids = new Map();
      for (const [topic, { description }] of channels) {
        ids.set(topic, server.addChannel(description));
      }
      clients.set(client, { server, ids });
      client.once("close", () => clients.delete(client));
      server.handleConnection(client, req.socket.remoteAddress);
    });
    ws.on("error", (err) => {
      console.error(err);
      stop = true;
      process.exitCode = 1;
    });
    httpServer.on("error", (err) => {
      console.error("HTTP/WS 监听失败:", err?.message ?? err);
      stop = true;
      process.exitCode = 1;
    });
    httpServer.listen(Number(opts.port), opts.host, () => {
      const { address, port } = httpServer.address();
      const shown = address.includes(":") ? `[${address}]` : address;
      console.log(`Lichtblick ws://${shown}:${port}`);
    });
    if (extraHttpPort > 0 && extraHttpPort !== Number(opts.port)) {
      extraHttpServer = createServer(handler);
      extraHttpServer.on("error", (err) => {
        console.error("附加 HTTP 端口不可用:", extraHttpPort, err?.message ?? err);
      });
      extraHttpServer.listen(extraHttpPort, opts.host);
    }
  }
  if (jointsBin) {
    jointsTask = (async () => {
      for await (const joints of liveJoints()) {
        latestJoints = joints;
        const ms = Date.now(),
          time = BigInt(ms) * 1000000n;
        const timestamp = {
          sec: Math.floor(ms / 1000),
          nsec: (ms % 1000) * 1000000,
        };
        const data = Buffer.from(
          JSON.stringify({ timestamp, name: JOINT_NAMES, position: joints }),
        );
        for (const [client, { server, ids }] of clients) {
          if (client.readyState === client.OPEN && client.bufferedAmount < 1024 * 1024) {
            server.sendMessage(ids.get("/joint_states"), time, data);
          }
        }
        record("/joint_states", time, data);
      }
    })().catch((err) => console.error("关节流失败:", err?.message ?? err));
  }
  // 周期补发 URDF 与规划轨迹：相机循环在真机执行期间会暂停，新连上的
  // 浏览器仍要能立即拿到机械臂模型与轨迹；规划点云每 500 ms 重发一次。
  if (urdf !== undefined || (scenePath !== undefined && channels.has("/armgs/plan"))) {
    periodicTask = (async () => {
      let tick = 0;
      while (!stop) {
        await delay(250);
        if (stop) break;
        const ready = readyPeers();
        if (ready.length === 0) {
          tick += 1;
          continue;
        }
        const time = BigInt(Date.now()) * 1000000n;
        if (urdf !== undefined && tick % 4 === 0) {
          const data = Buffer.from(JSON.stringify({ data: urdf }));
          for (const { server, ids } of ready) {
            server.sendMessage(ids.get("/robot_description"), time, data);
          }
        }
        if (scenePath !== undefined && channels.has("/armgs/plan") && tick % 2 === 0) {
          const data = Buffer.from(JSON.stringify(backend.planMarkers()));
          for (const { server, ids } of ready) {
            server.sendMessage(ids.get("/armgs/plan"), time, data);
          }
        }
        tick += 1;
      }
    })();
  }
  if (!useCamera) {
    // 关节流与 URDF/规划由 jointsTask、periodicTask 持续发布，这里只保持进程存活。
    while (!stop) await delay(200);
  }
  let sequence = 0,
    lastFrame = 0,
    pointFrame = 0,
    still;
  while (useCamera && !stop) {
    let frame;
    if (still) {
      frame = still;
    } else if (opts.view) {
      frame = await snapshot(opts.view);
      still = frame;
    } else {
      const next = await source.next();
      if (stop || next.done) break;
      latestCamera = next.value.camera;
      // 限速只作用于 live 帧；先丢弃再编码/发布，避免反压真机采集进程。
      if (!opts.once && frameIntervalMs > 0 && Date.now() - lastFrame < frameIntervalMs) {
        continue;
      }
      // 没有观看者也没有录制任务时连 PNG / 点云都不做。
      if (!opts.once && readyPeers().length === 0 && !writer) continue;
      const { camera, pose, rgb, depth } = next.value;
      frame = messages(camera, pose, rgb, depth, pointFrame++ % POINT_EVERY === 0);
      lastFrame = Date.now();
    }
    if (frame?.["/armgs/color"]?.data) {
      lastPreviewPng = Buffer.from(frame["/armgs/color"].data, "base64");
    }
    if (stop) break;
    // Decide once per RGB-D group. Slow viewers skip complete groups without
    // affecting the MCAP writer or forcing other viewers to reconnect.
    const ready = readyPeers();
    const ms = Date.now(),
      time = BigInt(ms) * 1000000n;
    const timestamp = {
      sec: Math.floor(ms / 1000),
      nsec: (ms % 1000) * 1000000,
    };
    for (const [topic, msg] of Object.entries(frame)) {
      const data = Buffer.from(
        JSON.stringify(
          topic === "/robot_description"
            ? msg
            : {
                ...msg,
                timestamp,
                ...([
                  "/armgs/color",
                  "/armgs/depth",
                  "/armgs/intrinsics",
                ].includes(topic)
                  ? { frame_id: "camera" }
                  : {}),
              },
        ),
      );
      for (const { server, ids } of ready) server.sendMessage(ids.get(topic), time, data);
      if (writer && (!still || sequence === 0)) record(topic, time, data);
    }
    if (opts.once) break;
    ++sequence;
    if (still) await delay(1000);
  }
} finally {
  stop = true;
  await backend.dispose?.();
  ws?.clients.forEach((c) => c.terminate());
  ws?.close();
  httpServer?.close();
  extraHttpServer?.close();
  try {
    await Promise.all([stopChild(child), stopChild(jointChild)]);
    await jointsTask?.catch(() => {});
    await periodicTask?.catch(() => {});
    await recordChain;
    if (started) await writer.end();
  } finally {
    await file?.close();
  }
}
