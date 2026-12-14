/**
 * 真机控制后端：用同一套 REST 协议对接「轨迹测试」面板。
 *
 * 规划用 gs_orbit 的离线预览（不发运动），执行/回零/点动用 gs_orbit 的对应模式；
 * 相机由桥接的 gs_telemetry 提供，执行 gs_orbit --execute 前暂停、结束后恢复，
 * 期间 /api/camera.jpg 显示最近保存的视角。状态结构与 MuJoCo 后端一致。
 */
import { spawn } from "node:child_process";
import { mkdir, readFile, readdir, stat } from "node:fs/promises";
import { join } from "node:path";
import { createInterface } from "node:readline";
import { mat4, quat } from "gl-matrix";
import { encode as encodePng } from "fast-png";

export const JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"];
export const JOINT_LIMITS = [
  [-2.618, 2.168],
  [0, 3.14],
  [-2.967, 0],
  [-1.745, 1.745],
  [-1.22, 1.22],
  [-2.0944, 2.0944],
];
export const DEFAULT_PLAN = {
  center_m: [0.32, 0.0, 0.1],
  radius_m: 0.16,
  count: 8,
  start_deg: 158.0,
  sweep_deg: 44.0,
  elevations_deg: [50.0, 60.0, 70.0],
  roll_deg: 0.0,
};

const DEG = Math.PI / 180;
const CHAIN_XYZ = [
  [0, 0, 0.123],
  [0, 0, 0],
  [0.28503, 0, 0],
  [-0.02198, -0.25075, 0],
  [0, 0, 0],
  [0, -0.091, 0],
];
const CHAIN_RX = [0, -Math.PI / 2, 0, Math.PI / 2, -Math.PI / 2, Math.PI / 2];
const CHAIN_RZ = [0, -172.22 * DEG, -102.78 * DEG, 0, 0, 0];
const POINT_FIELDS = [
  { name: "x", offset: 0, type: 7 },
  { name: "y", offset: 4, type: 7 },
  { name: "z", offset: 8, type: 7 },
  { name: "red", offset: 12, type: 1 },
  { name: "green", offset: 13, type: 1 },
  { name: "blue", offset: 14, type: 1 },
  { name: "alpha", offset: 15, type: 1 },
];

export class BackendError extends Error {
  constructor(message, status = 400) {
    super(message);
    this.name = "BackendError";
    this.status = status;
  }
}

/* ------------------------------ 运动学与图像工具 ------------------------------ */

function poseFromMatrix(m) {
  const x = m[12],
    y = m[13],
    z = m[14];
  const r20 = m[2],
    r21 = m[6],
    r22 = m[10];
  const r00 = m[0],
    r10 = m[1];
  const rpy = [
    Math.atan2(r21, r22),
    Math.atan2(-r20, Math.hypot(r21, r22)),
    Math.atan2(r10, r00),
  ];
  const q = mat4.getRotation(quat.create(), m);
  return { xyz: [x, y, z], rpy, quat: [q[0], q[1], q[2], q[3]] };
}

/** 基座系 FK（与 src/kinematics.cpp 相同的改进 DH 链）。 */
export function forward(joints, wrist) {
  const q = Array.from(joints);
  if (q.length !== 6 || !q.every(Number.isFinite)) {
    throw new Error("invalid joint angles");
  }
  const tip = mat4.create();
  for (let i = 0; i < 6; i++) {
    mat4.translate(tip, tip, CHAIN_XYZ[i]);
    mat4.rotateX(tip, tip, CHAIN_RX[i]);
    mat4.rotateZ(tip, tip, q[i] + CHAIN_RZ[i]);
  }
  const camera = mat4.multiply(mat4.create(), tip, wrist);
  return {
    ee: poseFromMatrix(tip),
    camera: poseFromMatrix(camera),
    eeMatrix: tip,
    cameraMatrix: camera,
  };
}

/** RPY -> 旋转矩阵，约定同 base_from_ee：Rz(rz) * Ry(ry) * Rx(rx)。 */
export function matrixFromRpy(rx, ry, rz) {
  const m = mat4.create();
  mat4.rotateZ(m, m, rz);
  mat4.rotateY(m, m, ry);
  mat4.rotateX(m, m, rx);
  return m;
}

export function poseMatrix(x, y, z, rx, ry, rz) {
  const m = matrixFromRpy(rx, ry, rz);
  m[12] = x;
  m[13] = y;
  m[14] = z;
  return m;
}

export function rotationAngle(a, b) {
  const qa = mat4.getRotation(quat.create(), a);
  const qb = mat4.getRotation(quat.create(), b);
  const dot = Math.min(1, Math.abs(quat.dot(qa, qb)));
  return 2 * Math.acos(dot);
}

export function parsePpm(buffer) {
  let i = 0;
  const token = () => {
    for (;;) {
      while (i < buffer.length && (buffer[i] === 32 || buffer[i] === 9 || buffer[i] === 10 || buffer[i] === 13)) i++;
      if (buffer[i] === 35) {
        while (i < buffer.length && buffer[i] !== 10) i++;
        continue;
      }
      break;
    }
    const start = i;
    while (i < buffer.length && buffer[i] !== 32 && buffer[i] !== 9 && buffer[i] !== 10 && buffer[i] !== 13) i++;
    return buffer.toString("ascii", start, i);
  };
  const magic = token();
  if (magic !== "P6") throw new Error("unsupported PPM format");
  const width = Number(token()),
    height = Number(token()),
    max = Number(token());
  if (!(width > 0 && height > 0) || max !== 255) throw new Error("invalid PPM header");
  if (buffer[i] === 13 && buffer[i + 1] === 10) i += 2;
  else if (buffer[i] === 32 || buffer[i] === 9 || buffer[i] === 10 || buffer[i] === 13) i++;
  const bytes = width * height * 3;
  if (buffer.length - i < bytes) throw new Error("truncated PPM");
  return { width, height, data: buffer.subarray(i, i + bytes) };
}

export function ppmToPng(ppm) {
  const png = encodePng(
    { width: ppm.width, height: ppm.height, data: ppm.data, channels: 3, depth: 8 },
    { zlib: { level: 0 } },
  );
  return Buffer.from(png);
}

function parsePoseCsv(text) {
  const lines = text.trim().split(/\r?\n/);
  if (lines.length < 2) throw new Error("pose.csv missing row");
  const head = lines[0].split(",").map((s) => s.trim());
  const cells = lines[1].split(",").map((s) => Number(s));
  const row = {};
  head.forEach((key, index) => {
    row[key] = cells[index];
  });
  for (const key of ["x_m", "y_m", "z_m", "rx_rad", "ry_rad", "rz_rad"]) {
    if (!Number.isFinite(row[key])) throw new Error("invalid pose.csv");
  }
  return row;
}

function parseOrbitCsv(text) {
  const lines = text.trim().split(/\r?\n/);
  if (lines.length < 2) return [];
  const head = lines[0].split(",").map((s) => s.trim());
  const rows = [];
  for (const line of lines.slice(1)) {
    if (!line.trim()) continue;
    const cells = line.split(",").map((s) => Number(s));
    const rec = {};
    head.forEach((key, index) => {
      rec[key] = cells[index];
    });
    const joints = [rec.j1_rad, rec.j2_rad, rec.j3_rad, rec.j4_rad, rec.j5_rad, rec.j6_rad];
    if (!joints.every(Number.isFinite)) continue;
    rows.push({ capture: rec.capture === 1, joints });
  }
  return rows;
}

/* --------------------------------- 参数与规划 --------------------------------- */

function number(value, name) {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    throw new BackendError("参数错误：" + name + " 不是有效数字");
  }
  return value;
}

export function normalizePlanParams(raw, fallback = DEFAULT_PLAN) {
  const input = raw != undefined && typeof raw === "object" && !Array.isArray(raw) ? raw : {};
  const pick = (key) => (input[key] !== undefined ? input[key] : fallback[key]);
  const center = pick("center_m");
  if (!Array.isArray(center) || center.length !== 3 || !center.every((v) => typeof v === "number" && Number.isFinite(v))) {
    throw new BackendError("参数错误：中心坐标需要 3 个有效数字");
  }
  if (Math.hypot(center[0], center[1], center[2]) > 2) {
    throw new BackendError("参数错误：目标中心超出规划范围");
  }
  const radius = number(pick("radius_m"), "半径");
  if (!(radius > 0 && radius <= 2)) throw new BackendError("参数错误：半径需在 0–2 m 之间");
  const count = number(pick("count"), "视角数");
  if (!Number.isInteger(count) || count < 2 || count > 1000) {
    throw new BackendError("参数错误：视角数需为 2–1000 的整数");
  }
  const start = number(pick("start_deg"), "起始角");
  if (Math.abs(start) > 360) throw new BackendError("参数错误：起始角需在 ±360° 内");
  const sweep = number(pick("sweep_deg"), "扫掠角");
  if (!(Math.abs(sweep) > 0 && Math.abs(sweep) <= 360)) {
    throw new BackendError("参数错误：扫掠角需在 0–360° 之间（不为 0）");
  }
  if (Math.abs(sweep) > 357 && Math.abs(sweep) < 360) {
    throw new BackendError("参数错误：扫掠角不能略小于 360°，请取 360° 或更小弧段");
  }
  const elevations = pick("elevations_deg");
  if (!Array.isArray(elevations) || elevations.length === 0 || elevations.length > 30) {
    throw new BackendError("参数错误：仰角层数需为 1–30 层");
  }
  const elev = elevations.map((v, i) => number(v, "第 " + (i + 1) + " 层仰角"));
  if (elev[0] < 0 || elev.some((v) => v >= 90)) {
    throw new BackendError("参数错误：仰角需在 0°–90° 之间");
  }
  for (let i = 1; i < elev.length; i++) {
    if (!(elev[i] >= elev[i - 1] + 3)) {
      throw new BackendError("参数错误：仰角层需逐层递增至少 3°");
    }
  }
  const roll = number(pick("roll_deg"), "滚转角");
  if (Math.abs(roll) > 360) throw new BackendError("参数错误：滚转角需在 ±360° 内");
  return {
    center_m: [center[0], center[1], center[2]],
    radius_m: radius,
    count,
    start_deg: start,
    sweep_deg: sweep,
    elevations_deg: elev,
    roll_deg: roll,
  };
}

/** 请求参数不可达时尝试的替代半径/仰角组合；只改半径与仰角，不动中心/角度/张数。 */
export function fallbackCandidates(requested) {
  const out = [];
  const seen = new Set();
  const key = (p) => p.radius_m.toFixed(4) + ":" + p.elevations_deg.join(",");
  const add = (radius, elevations) => {
    try {
      const p = normalizePlanParams({ ...requested, radius_m: radius, elevations_deg: elevations }, requested);
      if (seen.has(key(p))) return;
      seen.add(key(p));
      out.push(p);
    } catch {
      // 候选本身非法则跳过
    }
  };
  seen.add(key(requested));
  if (requested.elevations_deg.length === 3) {
    for (const elev of [
      [40, 48, 56],
      [42, 50, 58],
      [38, 46, 54],
      [40, 50, 60],
      [40, 46, 54],
    ]) {
      add(requested.radius_m, elev);
    }
    for (const radius of [0.16, 0.17, 0.15]) {
      for (const elev of [
        [40, 48, 56],
        [42, 50, 58],
      ]) {
        add(radius, elev);
      }
    }
    add(0.16, [40, 50, 60]);
  } else {
    for (const delta of [-4, -8, -10, -12]) {
      const shifted = requested.elevations_deg.map((v) => Math.max(0, Math.round((v + delta) * 10) / 10));
      add(requested.radius_m, shifted);
      for (const radius of [0.16, 0.17, 0.15]) add(radius, shifted);
    }
    for (const radius of [0.16, 0.17, 0.15]) add(radius, requested.elevations_deg);
  }
  return out;
}

function planPreviewArgs(p, options) {
  const args = [
    "--calibration",
    options.calibrationPath,
    "--center",
    String(p.center_m[0]),
    String(p.center_m[1]),
    String(p.center_m[2]),
    "--radius",
    String(p.radius_m),
    "--start",
    String(p.start_deg),
    "--sweep",
    String(p.sweep_deg),
    "--elevation",
    String(p.elevations_deg[0]),
  ];
  for (const layer of p.elevations_deg.slice(1)) args.push("--layer", String(layer));
  args.push("--count", String(p.count), "--roll", String(p.roll_deg), "--scene", options.scenePath);
  return args;
}

function planExecuteArgs(p, options, output) {
  return [
    ...planPreviewArgs(p, options),
    "--setup-mode",
    String(options.speedPercent),
    "--auto-start",
    "--execute",
    "--can",
    options.can,
    "--output",
    output,
  ];
}

function cleanError(stderr) {
  const lines = String(stderr ?? "")
    .split(/\r?\n/)
    .map((line) => line.trim())
    .filter(Boolean);
  for (let i = lines.length - 1; i >= 0; i--) {
    if (lines[i].startsWith("gs_orbit:")) return lines[i].replace(/^gs_orbit:\s*/, "");
  }
  return lines.at(-1) ?? "";
}

function runOrbit(bin, args, timeoutMs = 15000) {
  return new Promise((resolve) => {
    if (!bin) {
      resolve({ ok: false, error: "未找到 gs_orbit 可执行文件（用 --orbit 指定）" });
      return;
    }
    let stdout = "";
    let stderr = "";
    let settled = false;
    let timedOut = false;
    const child = spawn(bin, args, { stdio: ["ignore", "pipe", "pipe"] });
    const timer = setTimeout(() => {
      timedOut = true;
      child.kill("SIGKILL");
    }, timeoutMs);
    child.stdout.on("data", (chunk) => {
      stdout += chunk;
    });
    child.stderr.on("data", (chunk) => {
      stderr += chunk;
    });
    const finish = (result) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      resolve(result);
    };
    child.on("error", (error) => finish({ ok: false, error: "无法启动 gs_orbit：" + (error?.message ?? error) }));
    child.on("close", (code, signal) => {
      const rows = parseOrbitCsv(stdout);
      if (code === 0 && rows.length > 0) {
        finish({ ok: true, rows, stderr });
        return;
      }
      const detail = timedOut
        ? "规划超时"
        : cleanError(stderr) || (signal ? "规划进程被信号 " + signal + " 终止" : "规划失败（退出码 " + code + "）");
      finish({ ok: false, error: detail, stderr });
    });
  });
}

function emptyMarkers() {
  return {
    frame_id: "base",
    pose: { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
    point_stride: 16,
    fields: POINT_FIELDS,
    data: "",
  };
}

function markersFromRows(rows) {
  const data = Buffer.alloc(rows.length * 16);
  rows.forEach((row, index) => {
    const p = row.camera;
    data.writeFloatLE(p[0], index * 16);
    data.writeFloatLE(p[1], index * 16 + 4);
    data.writeFloatLE(p[2], index * 16 + 8);
    data[index * 16 + 12] = row.capture ? 89 : 255;
    data[index * 16 + 13] = row.capture ? 242 : 184;
    data[index * 16 + 14] = row.capture ? 158 : 64;
    data[index * 16 + 15] = 255;
  });
  return {
    frame_id: "base",
    pose: { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
    point_stride: 16,
    fields: POINT_FIELDS,
    data: data.toString("base64"),
  };
}

function normDeg(deg) {
  const v = deg % 360;
  return v < 0 ? v + 360 : v;
}

/* --------------------------------- 后端主体 --------------------------------- */

export function createRealBackend(options) {
  const {
    orbitBin,
    calibrationPath,
    calibration,
    scenePath,
    scene,
    can = "can0",
    capturesDir = "captures",
    speedPercent = 10,
    planDefaults,
    hooks = {},
    log = () => {},
  } = options;
  if (!calibration?.matrix || calibration.matrix.length !== 4) {
    throw new Error("real backend needs wrist calibration");
  }
  const wrist = mat4.transpose(mat4.create(), calibration.matrix.flat());
  const defaults = normalizePlanParams(planDefaults ?? DEFAULT_PLAN, DEFAULT_PLAN);

  let params = { ...defaults, center_m: [...defaults.center_m], elevations_deg: [...defaults.elevations_deg] };
  let plan = { valid: false, params, views: [], waypoint_count: 0, capture_count: 0, reachable: false, error: "" };
  let planRows = [];
  let planCaptureRows = new Map();
  let markers = emptyMarkers();
  let planVersion = 0;
  let mode = "idle";
  let stage = "等待操作";
  let message = "真机控制已就绪";
  let error = "";
  const processStartedAt = Date.now();
  let capture = { active: false, paused: false, done: false, dataset_dir: "", captured: 0, total: 0, views: [] };
  let progress = { waypoint: 0, waypoints: 0, capture: 0, captures: 0 };
  const views = new Map(); // index -> { info, png }
  let activeChild = null;
  let activeKind = null;
  let stopRequested = false;
  let resetAfterHome = false;
  let savedSeen = false;
  let scanTimer = null;
  let scanBusy = false;
  let lastStdout = "";
  let lastStderr = "";
  let commandQueue = Promise.resolve();
  let disposed = false;

  function resetCaptureState() {
    capture = { active: false, paused: false, done: false, dataset_dir: "", captured: 0, total: 0, views: [] };
    progress = { waypoint: 0, waypoints: 0, capture: 0, captures: 0 };
    views.clear();
    savedSeen = false;
  }

  function buildPlan(p, rows) {
    const outViews = [];
    const captureRows = new Map();
    let index = 0;
    for (const row of rows) {
      const fk = forward(row.joints, wrist);
      row.camera = fk.camera.xyz;
      row.ee = fk.ee;
      row.eeMatrix = fk.eeMatrix;
      if (row.capture) {
        index += 1;
        const dx = fk.camera.xyz[0] - p.center_m[0];
        const dy = fk.camera.xyz[1] - p.center_m[1];
        const dz = fk.camera.xyz[2] - p.center_m[2];
        const r = Math.hypot(dx, dy, dz);
        outViews.push({
          index,
          azimuth_deg: normDeg(Math.atan2(dy, dx) / DEG),
          elevation_deg: Math.asin(Math.max(-1, Math.min(1, dz / Math.max(r, 1e-9)))) / DEG,
          camera_xyz_m: fk.camera.xyz,
          ee_xyz_m: fk.ee.xyz,
          joints_rad: row.joints,
        });
        captureRows.set(index, row);
      }
    }
    return {
      valid: true,
      params: p,
      views: outViews,
      waypoint_count: rows.length,
      capture_count: index,
      reachable: true,
      error: "",
    };
  }

  async function planNow(rawParams) {
    if (!["idle", "done", "error"].includes(mode) || activeKind != null) {
      throw new BackendError("当前状态不可规划：请先停止采集或等待机械臂停止运动");
    }
    if (!scenePath) throw new BackendError("未配置真机场 scene 文件（桥接 --scene）");
    if (!orbitBin) throw new BackendError("未找到 gs_orbit 可执行文件（桥接 --orbit）");
    const requested = normalizePlanParams(rawParams, defaults);
    resetCaptureState();
    planRows = [];
    planCaptureRows = new Map();
    const attempts = [requested, ...fallbackCandidates(requested)];
    let effective = null;
    let rows = null;
    let firstError = "";
    for (const candidate of attempts) {
      const result = await runOrbit(orbitBin, planPreviewArgs(candidate, { calibrationPath, scenePath }), 12000);
      if (result.ok) {
        effective = candidate;
        rows = result.rows;
        break;
      }
      if (firstError === "") firstError = result.error;
      log("规划尝试失败:", JSON.stringify(candidate), result.error);
    }
    planVersion += 1;
    if (effective == null || rows == null) {
      params = { ...requested, center_m: [...requested.center_m], elevations_deg: [...requested.elevations_deg] };
      plan = {
        valid: false,
        params,
        views: [],
        waypoint_count: 0,
        capture_count: 0,
        reachable: false,
        error: "轨迹不可达或碰撞：" + (firstError || "规划失败"),
      };
      markers = emptyMarkers();
      mode = "idle";
      stage = "规划失败";
      message = plan.error;
      error = "";
      throw new BackendError(plan.error, 400);
    }
    params = effective;
    planRows = rows;
    plan = buildPlan(effective, rows);
    planCaptureRows = new Map();
    let captureNumber = 0;
    for (const row of rows) {
      if (row.capture) {
        captureNumber += 1;
        planCaptureRows.set(captureNumber, row);
      }
    }
    markers = markersFromRows(rows);
    mode = "idle";
    stage = "轨迹已规划";
    error = "";
    const adjusted = effective !== requested;
    const adjustNote = adjusted
      ? "原参数不可达，已自动调整为半径 " +
        effective.radius_m.toFixed(2) +
        " m、仰角 " +
        effective.elevations_deg.map((v) => v.toFixed(0)).join("/") +
        "°"
      : "";
    message = "轨迹已规划：" + plan.capture_count + " 个视角 / " + plan.waypoint_count + " 个航点" + (adjustNote ? "（" + adjustNote + "）" : "");
    return { message };
  }

  function timestampName(date = new Date()) {
    const pad = (v) => String(v).padStart(2, "0");
    return (
      "real_" +
      date.getFullYear() +
      pad(date.getMonth() + 1) +
      pad(date.getDate()) +
      "_" +
      pad(date.getHours()) +
      pad(date.getMinutes()) +
      pad(date.getSeconds())
    );
  }

  async function uniqueDatasetDir() {
    await mkdir(capturesDir, { recursive: true });
    const base = timestampName();
    for (let i = 0; i < 100; i++) {
      const name = i === 0 ? base : base + "_" + i;
      const dir = join(capturesDir, name);
      try {
        await stat(dir);
      } catch {
        return dir;
      }
    }
    throw new BackendError("无法创建新的采集目录");
  }

  async function buildViewInfo(index, rel, color, poseText) {
    const ppm = parsePpm(color);
    const png = ppmToPng(ppm);
    const pose = parsePoseCsv(poseText);
    const ee = poseMatrix(pose.x_m, pose.y_m, pose.z_m, pose.rx_rad, pose.ry_rad, pose.rz_rad);
    const camera = mat4.multiply(mat4.create(), ee, wrist);
    const cam = poseFromMatrix(camera);
    const center = params.center_m;
    const dx = cam.xyz[0] - center[0];
    const dy = cam.xyz[1] - center[1];
    const dz = cam.xyz[2] - center[2];
    const r = Math.hypot(dx, dy, dz);
    const planned = planCaptureRows.get(index);
    let residual_m = 0;
    let residual_rad = 0;
    if (planned != undefined) {
      residual_m = Math.hypot(
        pose.x_m - planned.ee.xyz[0],
        pose.y_m - planned.ee.xyz[1],
        pose.z_m - planned.ee.xyz[2],
      );
      residual_rad = rotationAngle(ee, planned.eeMatrix);
    }
    return {
      png,
      info: {
        index,
        file: rel,
        preview_url: "/api/views/" + index + ".jpg",
        azimuth_deg: normDeg(Math.atan2(dy, dx) / DEG),
        elevation_deg: Math.asin(Math.max(-1, Math.min(1, dz / Math.max(r, 1e-9)))) / DEG,
        camera_xyz_m: cam.xyz,
        residual_m,
        residual_rad,
      },
    };
  }

  async function scanViews() {
    if (capture.dataset_dir === "") return;
    const root = capture.dataset_dir;
    let entries;
    try {
      entries = await readdir(root, { withFileTypes: true });
    } catch {
      return;
    }
    const viewDirs = [];
    for (const entry of entries) {
      if (!entry.isDirectory() || !/^session_\d+$/.test(entry.name)) continue;
      const sessionDir = join(root, entry.name);
      let children;
      try {
        children = await readdir(sessionDir, { withFileTypes: true });
      } catch {
        continue;
      }
      for (const child of children) {
        if (child.isDirectory() && /^\d{3}$/.test(child.name)) {
          viewDirs.push({ index: Number(child.name), rel: entry.name + "/" + child.name, abs: join(sessionDir, child.name) });
        }
      }
    }
    viewDirs.sort((a, b) => a.index - b.index);
    let changed = false;
    for (const dir of viewDirs) {
      if (views.has(dir.index)) continue;
      let color, poseText;
      try {
        [color, poseText] = await Promise.all([
          readFile(join(dir.abs, "color.ppm")),
          readFile(join(dir.abs, "pose.csv"), "utf8"),
        ]);
      } catch {
        continue;
      }
      try {
        const built = await buildViewInfo(dir.index, dir.rel, color, poseText);
        views.set(dir.index, built);
        changed = true;
      } catch (err) {
        log("视角解析失败:", dir.rel, err?.message ?? err);
      }
    }
    if (changed || capture.views.length !== views.size) {
      const ordered = [...views.values()].sort((a, b) => a.info.index - b.info.index);
      capture.views = ordered.map((item) => item.info);
      capture.captured = capture.views.length;
      if (!capture.total || capture.total < capture.captured) {
        capture.total = Math.max(capture.total, plan.capture_count || 0, capture.captured);
      }
      progress.capture = capture.captured;
      progress.captures = Math.max(progress.captures, capture.total);
      const latest = ordered.at(-1);
      if (latest?.png) hooks.setPreviewPng?.(latest.png);
    }
  }

  function startScanLoop() {
    if (scanTimer != null) clearInterval(scanTimer);
    scanTimer = setInterval(() => {
      if (scanBusy) return;
      scanBusy = true;
      void scanViews()
        .catch(() => undefined)
        .finally(() => {
          scanBusy = false;
        });
    }, 400);
  }

  function stopScanLoop() {
    if (scanTimer != null) {
      clearInterval(scanTimer);
      scanTimer = null;
    }
  }

  function parseCaptureLine(line) {
    const text = line.trim();
    if (text === "") return;
    lastStdout = text;
    log("[orbit]", text);
    let match = /^Waypoint (\d+)\/(\d+), saved (\d+)/.exec(text);
    if (match) {
      progress.waypoint = Number(match[1]);
      progress.waypoints = Number(match[2]);
      progress.capture = Number(match[3]);
      progress.captures = Math.max(progress.captures, plan.capture_count || 0);
      capture.captured = Math.max(capture.captured, Number(match[3]));
      stage = "沿轨迹移动（已保存 " + match[3] + "/" + (plan.capture_count || match[2]) + " 视角）";
      return;
    }
    if (/^Auto start:/.test(text)) {
      stage = "移动到首个视角";
      return;
    }
    match = /^Approach step (\d+)\/(\d+)/.exec(text);
    if (match) {
      stage = "移动到首个视角（" + match[1] + "/" + match[2] + "）";
      message = stage;
      return;
    }
    if (/^(Joint approach|Joint step|Approach )/.test(text)) {
      stage = "移动到首个视角";
      message = stage;
      return;
    }
    match = /^Paused/.exec(text);
    if (match) {
      mode = "paused";
      capture.paused = true;
      stage = "已暂停";
      message = "已暂停，点击继续恢复";
      return;
    }
    match = /^Resumed/.exec(text);
    if (match) {
      mode = "running";
      capture.paused = false;
      stage = "继续运行";
      message = "已继续运行";
      return;
    }
    match = /^Saved (\d+) views/.exec(text);
    if (match) {
      savedSeen = true;
      progress.capture = Number(match[1]);
      return;
    }
  }

  function parseHomeLine(line) {
    const text = line.trim();
    if (text === "") return;
    lastStdout = text;
    log("[orbit]", text);
    if (text.startsWith("Home: via retract")) stage = "回零中（先收拢再回观察位）";
    else if (text.startsWith("Home: direct")) stage = "回零中：观察位";
    else if (text.startsWith("Home reached")) stage = resetAfterHome ? "复位完成" : "已回零（观察位）";
  }

  function parseJogLine(line) {
    const text = line.trim();
    if (text === "") return;
    lastStdout = text;
    log("[orbit]", text);
  }

  function attachProcess(proc, kind) {
    activeChild = proc;
    activeKind = kind;
    lastStdout = "";
    lastStderr = "";
    let closed = false;
    let spawnFailed = null;
    const stdout = createInterface({ input: proc.stdout });
    const stderr = createInterface({ input: proc.stderr });
    stdout.on("line", (line) => {
      if (kind === "capture") parseCaptureLine(line);
      else if (kind === "home" || kind === "reset") parseHomeLine(line);
      else parseJogLine(line);
    });
    stderr.on("line", (line) => {
      const text = line.trim();
      if (text !== "") lastStderr = text;
    });
    proc.on("error", (err) => {
      spawnFailed = err;
      log("git process error:", err?.message ?? err);
    });
    proc.on("close", (code, signal) => {
      if (closed) return;
      closed = true;
      if (spawnFailed != null) {
        lastStderr = "无法启动 gs_orbit：" + (spawnFailed?.message ?? spawnFailed);
        code = -1;
      }
      void finishProcess(kind, proc, code, signal);
    });
  }

  async function resumeCamera() {
    try {
      await hooks.resumeCamera?.();
    } catch (err) {
      log("恢复相机失败:", err?.message ?? err);
    }
  }

  async function finishProcess(kind, proc, code, signal) {
    if (activeChild !== proc) return;
    stopScanLoop();
    activeChild = null;
    activeKind = null;
    if (kind === "capture") {
      await scanViews().catch(() => undefined);
      if (stopRequested) {
        mode = "idle";
        capture.active = false;
        capture.paused = false;
        capture.done = false;
        stage = "已停止";
        message = "已停止采集，已保存 " + capture.captured + " 个视角（数据集保留）";
        error = "";
      } else if (code === 0 && (savedSeen || capture.captured > 0)) {
        mode = "done";
        capture.active = false;
        capture.paused = false;
        capture.done = true;
        progress.waypoint = progress.waypoints;
        progress.capture = capture.captured;
        progress.captures = Math.max(progress.captures, capture.total);
        stage = "采集完成";
        message = "已保存 " + capture.captured + " 个视角 → " + capture.dataset_dir;
        error = "";
      } else {
        const detail = cleanError(lastStderr) || lastStdout || (signal ? "进程被信号 " + signal + " 终止" : "执行失败（退出码 " + code + "）");
        mode = "error";
        capture.active = false;
        capture.paused = false;
        capture.done = false;
        stage = "执行失败";
        error = detail;
        message = "执行失败：" + detail;
      }
      await resumeCamera();
      return;
    }
    if (kind === "reset") {
      if (code === 0) {
        resetCaptureState();
        params = { ...defaults, center_m: [...defaults.center_m], elevations_deg: [...defaults.elevations_deg] };
        plan = { valid: false, params, views: [], waypoint_count: 0, capture_count: 0, reachable: false, error: "" };
        planRows = [];
        planCaptureRows = new Map();
        markers = emptyMarkers();
        planVersion += 1;
        mode = "idle";
        stage = "已复位（观察位）";
        message = "已复位（观察位）";
        error = "";
      } else {
        const detail = cleanError(lastStderr) || lastStdout || "回零失败";
        mode = "error";
        stage = "复位失败";
        error = detail;
        message = "复位失败：" + detail;
      }
      resetAfterHome = false;
      return;
    }
    if (kind === "home") {
      if (code === 0) {
        mode = "idle";
        stage = "已回零（观察位）";
        message = "已回零（观察位）";
        error = "";
      } else {
        const detail = cleanError(lastStderr) || lastStdout || "回零失败";
        mode = "error";
        stage = "回零失败";
        error = detail;
        message = "回零失败：" + detail;
      }
      return;
    }
    if (kind === "jog") {
      if (code === 0) {
        mode = "idle";
        stage = "手动摆位完成";
        message = "手动摆位完成";
        error = "";
      } else {
        const detail = cleanError(lastStderr) || lastStdout || "手动摆位失败";
        mode = "error";
        stage = "手动摆位失败";
        error = detail;
        message = "手动摆位失败：" + detail;
      }
    }
  }

  async function startNow() {
    if (mode === "running" || mode === "paused" || mode === "homing" || activeKind != null) {
      throw new BackendError("当前机械臂正在运动，请稍候或先停止");
    }
    if (!plan.valid) {
      await planNow(params);
    }
    if (!orbitBin) throw new BackendError("未找到 gs_orbit 可执行文件（桥接 --orbit）");
    const output = await uniqueDatasetDir();
    stopRequested = false;
    resetAfterHome = false;
    resetCaptureState();
    capture = {
      active: true,
      paused: false,
      done: false,
      dataset_dir: output,
      captured: 0,
      total: plan.capture_count,
      views: [],
    };
    progress = { waypoint: 0, waypoints: plan.waypoint_count, capture: 0, captures: plan.capture_count };
    views.clear();
    mode = "running";
    stage = "准备执行";
    error = "";
    message = "开始自动采集：" + plan.capture_count + " 个视角";
    try {
      await hooks.pauseCamera?.();
    } catch (err) {
      log("暂停相机失败:", err?.message ?? err);
    }
    if (disposed) return { message: "正在关闭" };
    const args = planExecuteArgs(params, { calibrationPath, scenePath, can, speedPercent }, output);
    const proc = spawn(orbitBin, args, { stdio: ["ignore", "pipe", "pipe"] });
    startScanLoop();
    attachProcess(proc, "capture");
    return { message: "已开始自动采集：" + plan.capture_count + " 个视角" };
  }

  async function homeNow() {
    if (mode === "running" || mode === "paused" || activeKind != null) {
      throw new BackendError("机械臂正在运动，请稍候或先停止采集");
    }
    if (!orbitBin) throw new BackendError("未找到 gs_orbit 可执行文件（桥接 --orbit）");
    if (!scenePath) throw new BackendError("未配置真机场 scene 文件（桥接 --scene）");
    resetAfterHome = false;
    mode = "homing";
    stage = "回零中";
    message = "回零中：观察位";
    error = "";
    const proc = spawn(
      orbitBin,
      ["--home", "--calibration", calibrationPath, "--scene", scenePath, "--can", can, "--setup-mode", String(speedPercent)],
      { stdio: ["ignore", "pipe", "pipe"] },
    );
    attachProcess(proc, "home");
    return { message: "回零中" };
  }

  async function resetNow() {
    if (mode === "running" || mode === "paused" || activeKind != null) {
      throw new BackendError("机械臂正在运动，请先停止采集");
    }
    if (!orbitBin) throw new BackendError("未找到 gs_orbit 可执行文件（桥接 --orbit）");
    if (!scenePath) throw new BackendError("未配置真机场 scene 文件（桥接 --scene）");
    resetAfterHome = true;
    mode = "homing";
    stage = "复位中：回零";
    message = "复位中：回零到观察位";
    error = "";
    const proc = spawn(
      orbitBin,
      ["--home", "--calibration", calibrationPath, "--scene", scenePath, "--can", can, "--setup-mode", String(speedPercent)],
      { stdio: ["ignore", "pipe", "pipe"] },
    );
    attachProcess(proc, "reset");
    return { message: "正在回零并复位" };
  }

  async function jogNow(jointsRaw) {
    if (mode !== "idle" || activeKind != null) throw new BackendError("仅空闲状态可手动摆位");
    if (!Array.isArray(jointsRaw) || jointsRaw.length !== 6 || !jointsRaw.every((v) => typeof v === "number" && Number.isFinite(v))) {
      throw new BackendError("关节角需要 6 个有效数字");
    }
    for (let i = 0; i < 6; i++) {
      const [lo, hi] = JOINT_LIMITS[i];
      if (jointsRaw[i] < lo || jointsRaw[i] > hi) {
        throw new BackendError("关节 " + (i + 1) + " 超出范围 " + lo.toFixed(2) + " ~ " + hi.toFixed(2) + " rad");
      }
    }
    if (!orbitBin) throw new BackendError("未找到 gs_orbit 可执行文件（桥接 --orbit）");
    if (!scenePath) throw new BackendError("未配置真机场 scene 文件（桥接 --scene）");
    mode = "homing";
    stage = "手动摆位中";
    message = "移动到手动关节角";
    error = "";
    const proc = spawn(
      orbitBin,
      [
        "--jog",
        ...jointsRaw.map((v) => String(v)),
        "--calibration",
        calibrationPath,
        "--scene",
        scenePath,
        "--can",
        can,
        "--setup-mode",
        String(speedPercent),
      ],
      { stdio: ["ignore", "pipe", "pipe"] },
    );
    attachProcess(proc, "jog");
    return { message: "已发送关节目标" };
  }

  async function pauseNow() {
    if (mode !== "running" || activeKind !== "capture" || activeChild == null) {
      throw new BackendError("当前没有正在运行的采集");
    }
    activeChild.kill("SIGUSR1");
    mode = "paused";
    capture.paused = true;
    stage = "已暂停";
    message = "已暂停，点击继续恢复";
    return { message: "已暂停" };
  }

  async function resumeNow() {
    if (mode !== "paused" || activeKind !== "capture" || activeChild == null) {
      throw new BackendError("当前没有已暂停的采集");
    }
    activeChild.kill("SIGUSR2");
    mode = "running";
    capture.paused = false;
    stage = "继续运行";
    message = "已继续运行";
    return { message: "已继续运行" };
  }

  async function stopNow() {
    if (activeKind !== "capture" || activeChild == null || !(mode === "running" || mode === "paused")) {
      throw new BackendError("当前没有正在运行的采集");
    }
    stopRequested = true;
    stage = "正在停止";
    message = "正在停止采集…";
    const proc = activeChild;
    proc.kill("SIGINT");
    setTimeout(() => {
      if (activeChild === proc && proc.exitCode === null) proc.kill("SIGKILL");
    }, 8000).unref?.();
    return { message: "正在停止采集" };
  }

  async function dispatch(body) {
    const cmd = body?.cmd;
    switch (cmd) {
      case "plan":
        return planNow(body.params);
      case "start":
        return startNow();
      case "pause":
        return pauseNow();
      case "resume":
        return resumeNow();
      case "stop":
        return stopNow();
      case "home":
        return homeNow();
      case "reset":
        return resetNow();
      case "jog":
        return jogNow(body.joints_rad);
      default:
        throw new BackendError("未知命令：" + String(cmd), 400);
    }
  }

  function command(body) {
    const run = () => dispatch(body);
    const next = commandQueue.then(run, run);
    commandQueue = next.then(
      () => undefined,
      () => undefined,
    );
    return next;
  }

  function state() {
    const joints = hooks.getJoints?.();
    let robot;
    if (Array.isArray(joints) && joints.length === 6 && joints.every(Number.isFinite)) {
      const fk = forward(joints, wrist);
      robot = {
        model: "AgileX PiPER + AGX Gripper",
        joint_names: JOINT_NAMES,
        joints_rad: Array.from(joints),
        joint_targets_rad: Array.from(joints),
        joint_limits_rad: JOINT_LIMITS,
        ee: { xyz_m: fk.ee.xyz, rpy_rad: fk.ee.rpy },
        camera: {
          xyz_m: fk.camera.xyz,
          quat_xyzw: fk.camera.quat,
          rpy_rad: fk.camera.rpy,
        },
      };
    }
    const cam = hooks.getCamera?.() ?? {};
    const width = Number.isFinite(cam.width) && cam.width > 0 ? cam.width : 848;
    const height = Number.isFinite(cam.height) && cam.height > 0 ? cam.height : 530;
    const fx = Number.isFinite(cam.fx) && cam.fx > 0 ? cam.fx : 409.47;
    const fy = Number.isFinite(cam.fy) && cam.fy > 0 ? cam.fy : 409.47;
    const cx = Number.isFinite(cam.cx) ? cam.cx : 424;
    const cy = Number.isFinite(cam.cy) ? cam.cy : 265;
    return {
      server_time_ms: Date.now(),
      backend: "real",
      sim: {
        mode,
        stage,
        message,
        error,
        progress: { ...progress },
        sim_time_s: Math.round((Date.now() - processStartedAt) / 100) / 10,
      },
      robot,
      calibration: {
        path: calibrationPath,
        mount: "wrist",
        matrix: calibration.matrix,
      },
      camera: {
        width,
        height,
        fx,
        fy,
        cx,
        cy,
        fovy_deg: (2 * Math.atan(height / 2 / fy)) / DEG,
        url: "/api/camera.jpg",
      },
      target: {
        center_m: params.center_m,
        object_radius_m: scene?.object_radius_m ?? 0.05,
      },
      plan: {
        valid: plan.valid,
        params,
        views: plan.views,
        waypoint_count: plan.waypoint_count,
        capture_count: plan.capture_count,
        reachable: plan.reachable,
        error: plan.error,
      },
      capture: {
        active: capture.active,
        paused: capture.paused,
        done: capture.done,
        dataset_dir: capture.dataset_dir,
        captured: capture.captured,
        total: capture.total,
        views: capture.views,
      },
    };
  }

  async function viewPreview(index) {
    let item = views.get(index);
    if (item == undefined) {
      await scanViews().catch(() => undefined);
      item = views.get(index);
    }
    return item?.png;
  }

  async function transforms() {
    if (capture.dataset_dir === "") return undefined;
    try {
      return await readFile(join(capture.dataset_dir, "transforms.json"));
    } catch {
      return undefined;
    }
  }

  async function dispose() {
    disposed = true;
    stopScanLoop();
    const proc = activeChild;
    if (proc != null && proc.exitCode === null) {
      try {
        proc.kill("SIGINT");
      } catch {
        // ignore
      }
      await new Promise((resolve) => {
        const timer = setTimeout(() => {
          try {
            proc.kill("SIGKILL");
          } catch {
            // ignore
          }
          resolve();
        }, 4000);
        proc.once("close", () => {
          clearTimeout(timer);
          resolve();
        });
      });
    }
    activeChild = null;
    activeKind = null;
  }

  return {
    state,
    command,
    viewPreview,
    transforms,
    planMarkers: () => markers,
    planVersion: () => planVersion,
    dispose,
    defaults: () => defaults,
  };
}
