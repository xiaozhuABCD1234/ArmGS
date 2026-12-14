/**
 * 控制后端（MuJoCo 仿真或真机）REST 契约（sim/docs/api.md）与面板共用的纯函数。
 * 这里不依赖 React 或浏览器全局，便于单测参数校验与 API 地址推导。
 */

export const POLL_INTERVAL_MS = 400;
export const CAMERA_REFRESH_MS = 500;

const STATE_TIMEOUT_MS = 3000;
const COMMAND_TIMEOUT_MS = 8000;
const PLAN_TIMEOUT_MS = 15000;

/** 建立 HTTP 连接失败时的统一文案，面板的离线提示也复用该常量。 */
export const CONNECT_ERROR_MESSAGE = "无法连接控制后端";

export type SimMode =
  | "idle"
  | "planning"
  | "running"
  | "paused"
  | "done"
  | "error"
  | "homing"
  | "unknown";

export const MODE_LABELS: Record<SimMode, string> = {
  idle: "空闲",
  planning: "规划中",
  running: "运行中",
  paused: "已暂停",
  done: "已完成",
  error: "错误",
  homing: "回零中",
  unknown: "未知状态",
};

export type PlanParams = {
  center_m: [number, number, number];
  radius_m: number;
  count: number;
  start_deg: number;
  sweep_deg: number;
  elevations_deg: number[];
  roll_deg: number;
};

/** sim/docs/api.md 示例中的默认规划参数。 */
export const DEFAULT_PLAN_PARAMS: PlanParams = {
  center_m: [0.32, 0.0, 0.1],
  radius_m: 0.16,
  count: 8,
  start_deg: 158.0,
  sweep_deg: 44.0,
  // 50/60/70 而不是 45/57/69：点选「顶面+桌面」得到真实物体中心 z≈0.07 时，
  // 后者会超出 J5 腕部限位；前者同时覆盖默认中心与点选中心（见 planner_test）。
  elevations_deg: [50.0, 60.0, 70.0],
  roll_deg: 0.0,
};

export type PlanView = {
  index: number;
  azimuth_deg: number;
  elevation_deg: number;
  camera_xyz_m: [number, number, number];
  ee_xyz_m?: [number, number, number];
  joints_rad?: number[];
};

export type CaptureView = {
  index: number;
  file: string;
  preview_url: string;
  azimuth_deg: number;
  elevation_deg: number;
  camera_xyz_m: [number, number, number];
  residual_m: number;
  residual_rad: number;
};

export type SimProgress = {
  waypoint: number;
  waypoints: number;
  capture: number;
  captures: number;
};

export type RobotState = {
  model: string;
  joint_names: string[];
  joints_rad: number[];
  joint_limits_rad?: Array<[number, number]>;
  ee_xyz_m?: [number, number, number];
  ee_rpy_rad?: [number, number, number];
};

export type CameraInfo = {
  width: number;
  height: number;
  url: string;
};

export type PlanState = {
  valid: boolean;
  params?: PlanParams;
  views: PlanView[];
  waypoint_count: number;
  capture_count: number;
  reachable: boolean;
  error: string;
};

export type CaptureState = {
  active: boolean;
  paused: boolean;
  done: boolean;
  dataset_dir: string;
  captured: number;
  total: number;
  views: CaptureView[];
};

export type SimState = {
  server_time_ms: number;
  sim: {
    mode: SimMode;
    stage: string;
    message: string;
    error: string;
    progress: SimProgress;
    sim_time_s: number;
  };
  robot?: RobotState;
  camera: CameraInfo;
  plan: PlanState;
  capture: CaptureState;
};

export type SimpleCommandName = "start" | "pause" | "resume" | "stop" | "home" | "reset";

export type SimCommand =
  | { cmd: "plan"; params: PlanParams }
  | { cmd: SimpleCommandName }
  | { cmd: "jog"; joints_rad: number[] };

export type CommandResult = {
  ok: boolean;
  message: string;
  error: string;
};

/** 网络/HTTP 层错误，message 已经是可直接展示的中文。 */
export class ApiError extends Error {
  public constructor(message: string) {
    super(message);
    this.name = "ApiError";
  }
}

export function errorMessage(error: unknown): string {
  if (error instanceof Error) {
    return error.message;
  }
  return String(error);
}

/* ------------------------------- API 地址推导 ------------------------------- */

export type LocationLike = {
  search?: string;
  origin?: string;
  protocol?: string;
  hostname?: string;
  port?: string;
};

/**
 * API base 推导顺序（见 sim/docs/api.md）：
 * 1. ?api= 直接指定（允许 http(s)://host:port、/相对路径，末尾的 /api 会被去掉）；
 * 2. ?connect= 的 host（ws://host:8765 -> http://host:8765）；
 * 3. 同源（页面由仿真进程托管）或开发服务器 8090 时回退到 http://<hostname>:8765。
 */
export function deriveApiBase(location?: LocationLike): string {
  const source: LocationLike =
    location ?? (typeof globalThis.location === "undefined" ? {} : globalThis.location);
  const params = new URLSearchParams(source.search ?? "");
  const origin = source.origin && source.origin !== "null" ? source.origin : undefined;

  const api = params.get("api");
  if (api != undefined && api.trim() !== "") {
    const base = normalizeApiBase(api, origin);
    if (base !== "") {
      return base;
    }
  }

  const connect = params.get("connect");
  if (connect != undefined && connect.trim() !== "") {
    const value = connect.trim();
    const hasScheme = /^[a-z][a-z\d+.-]*:\/\//i.test(value);
    // 只给了主机名、没写协议和端口时，按仿真默认端口 8765 处理。
    if (!hasScheme && !/:\d+(?:\/|$)/.test(value)) {
      const base = normalizeApiBase(`${value}:8765`, origin);
      if (base !== "") {
        return base;
      }
    }
    let parsed: URL | undefined;
    try {
      parsed = new URL(hasScheme ? value : `ws://${value}`);
    } catch {
      parsed = undefined;
    }
    if (parsed?.host != undefined && parsed.host !== "") {
      const protocol = parsed.protocol === "wss:" || parsed.protocol === "https:" ? "https:" : "http:";
      return `${protocol}//${parsed.host}`;
    }
    const base = normalizeApiBase(value, origin);
    if (base !== "") {
      return base;
    }
  }

  const protocol = source.protocol ?? "http:";
  const hostname = source.hostname != undefined && source.hostname !== "" ? source.hostname : "127.0.0.1";
  const port = source.port ?? "";
  const isHttp = protocol === "http:" || protocol === "https:";
  // npm run dev 固定监听 8090，其余同源页面都视为仿真进程自己托管的静态资源。
  if (isHttp && port !== "8090") {
    if (origin != undefined) {
      const base = normalizeApiBase(origin, origin);
      if (base !== "") {
        return base;
      }
    }
    return `${protocol}//${hostname}${port !== "" ? `:${port}` : ""}`;
  }
  return `${protocol === "https:" ? "https:" : "http:"}//${hostname}:8765`;
}

function normalizeApiBase(value: string, origin?: string): string {
  let base = value.trim();
  if (base === "") {
    return "";
  }
  base = base.replace(/^ws:\/\//i, "http://").replace(/^wss:\/\//i, "https://");
  if (base.startsWith("/")) {
    base = `${origin ?? ""}${base}`;
  } else if (!/^[a-z][a-z\d+.-]*:\/\//i.test(base)) {
    base = `http://${base}`;
  }
  base = base.replace(/\/+$/, "");
  base = base.replace(/\/api$/i, "");
  return base;
}

/** 把后端返回的 /api/... 或相对资源路径解析到 API base 上。 */
export function resolveAssetUrl(apiBase: string, path: string): string {
  const trimmed = path.trim();
  if (trimmed === "") {
    return apiBase;
  }
  if (/^[a-z][a-z\d+.-]*:\/\//i.test(trimmed)) {
    return trimmed;
  }
  if (trimmed.startsWith("//")) {
    return `${apiBase.startsWith("https:") ? "https:" : "http:"}${trimmed}`;
  }
  if (trimmed.startsWith("/")) {
    try {
      return new URL(trimmed, `${apiBase}/`).toString();
    } catch {
      return `${apiBase}${trimmed}`;
    }
  }
  return `${apiBase.replace(/\/+$/, "")}/${trimmed}`;
}

/** 给 JPEG 地址追加时间戳，绕开浏览器缓存。 */
export function cacheBustedUrl(url: string, stamp: number): string {
  const hashIndex = url.indexOf("#");
  const base = hashIndex >= 0 ? url.slice(0, hashIndex) : url;
  const hash = hashIndex >= 0 ? url.slice(hashIndex) : "";
  return `${base}${base.includes("?") ? "&" : "?"}t=${stamp}${hash}`;
}

/* -------------------------------- REST 调用 -------------------------------- */

async function request(
  url: string,
  init: RequestInit,
  timeoutMs: number,
  signal?: AbortSignal,
): Promise<Response> {
  const controller = new AbortController();
  let timedOut = false;
  const timer = setTimeout(() => {
    timedOut = true;
    controller.abort();
  }, timeoutMs);
  const onAbort = () => {
    controller.abort();
  };
  if (signal != undefined) {
    if (signal.aborted) {
      controller.abort();
    } else {
      signal.addEventListener("abort", onAbort, { once: true });
    }
  }
  try {
    return await fetch(url, { ...init, signal: controller.signal });
  } catch (error) {
    if (signal?.aborted === true) {
      throw error;
    }
    if (timedOut) {
      throw new ApiError("控制后端响应超时");
    }
    throw new ApiError(CONNECT_ERROR_MESSAGE);
  } finally {
    clearTimeout(timer);
    signal?.removeEventListener("abort", onAbort);
  }
}

export async function fetchSimState(apiBase: string, signal?: AbortSignal): Promise<SimState> {
  const response = await request(
    `${apiBase}/api/state`,
    { cache: "no-store", headers: { Accept: "application/json" } },
    STATE_TIMEOUT_MS,
    signal,
  );
  if (!response.ok) {
    throw new ApiError(`控制后端返回 HTTP ${response.status}`);
  }
  let raw: unknown;
  try {
    raw = await response.json();
  } catch (error) {
    if (signal?.aborted === true) {
      throw error;
    }
    throw new ApiError("控制状态响应不是有效 JSON");
  }
  return normalizeSimState(raw);
}

export async function sendCommand(
  apiBase: string,
  command: SimCommand,
  signal?: AbortSignal,
): Promise<CommandResult> {
  const timeout = command.cmd === "plan" ? PLAN_TIMEOUT_MS : COMMAND_TIMEOUT_MS;
  const response = await request(
    `${apiBase}/api/command`,
    {
      method: "POST",
      headers: { "Content-Type": "application/json", Accept: "application/json" },
      body: JSON.stringify(command),
    },
    timeout,
    signal,
  );
  let raw: unknown;
  try {
    raw = await response.json();
  } catch (error) {
    if (signal?.aborted === true) {
      throw error;
    }
    raw = undefined;
  }
  const payload = record(raw);
  const ok = response.ok && payload.ok === true;
  if (ok) {
    return { ok: true, message: str(payload.message) || "命令已执行", error: "" };
  }
  const fallback = response.ok ? "控制后端响应格式异常" : `命令失败（HTTP ${response.status}）`;
  return { ok: false, message: str(payload.message), error: str(payload.error) || fallback };
}

/* ------------------------------- 状态归一化 ------------------------------- */

export function normalizeSimState(raw: unknown): SimState {
  if (typeof raw !== "object" || raw == undefined || Array.isArray(raw)) {
    throw new ApiError("控制状态响应格式异常");
  }
  const root = raw as Record<string, unknown>;
  const simRaw = record(root.sim);
  if (Object.keys(simRaw).length === 0) {
    throw new ApiError("控制状态响应缺少 sim 字段");
  }

  const planRaw = record(root.plan);
  const planValid = bool(planRaw.valid, false);
  const plan: PlanState = {
    valid: planValid,
    params: normalizePlanParams(planRaw.params),
    views: list(planRaw.views).map((item, index) => normalizePlanView(item, index + 1)),
    waypoint_count: num(planRaw.waypoint_count),
    capture_count: num(planRaw.capture_count),
    reachable: bool(planRaw.reachable, planValid),
    error: str(planRaw.error),
  };

  const captureRaw = record(root.capture);
  const capture: CaptureState = {
    active: bool(captureRaw.active),
    paused: bool(captureRaw.paused),
    done: bool(captureRaw.done),
    dataset_dir: str(captureRaw.dataset_dir),
    captured: num(captureRaw.captured),
    total: num(captureRaw.total),
    views: list(captureRaw.views)
      .map((item, index) => normalizeCaptureView(item, index + 1))
      .filter((item): item is CaptureView => item != undefined),
  };

  const progressRaw = record(simRaw.progress);
  const progress: SimProgress = {
    waypoint: num(progressRaw.waypoint),
    waypoints: num(progressRaw.waypoints),
    capture: num(progressRaw.capture),
    captures: num(progressRaw.captures),
  };

  const cameraRaw = record(root.camera);
  const width = num(cameraRaw.width, 848);
  const height = num(cameraRaw.height, 530);
  const camera: CameraInfo = {
    width: width > 0 ? width : 848,
    height: height > 0 ? height : 530,
    url: str(cameraRaw.url) || "/api/camera.jpg",
  };

  const robotRaw = record(root.robot);
  const robot: RobotState | undefined =
    Object.keys(robotRaw).length === 0
      ? undefined
      : {
          model: str(robotRaw.model),
          joint_names: stringList(robotRaw.joint_names),
          joints_rad: finiteList(robotRaw.joints_rad) ?? [],
          joint_limits_rad: normalizeJointLimits(robotRaw.joint_limits_rad),
          ee_xyz_m: vec3(record(robotRaw.ee).xyz_m),
          ee_rpy_rad: vec3(record(robotRaw.ee).rpy_rad),
        };

  return {
    server_time_ms: num(root.server_time_ms),
    sim: {
      mode: normalizeMode(simRaw.mode),
      stage: str(simRaw.stage),
      message: str(simRaw.message),
      error: str(simRaw.error),
      progress,
      sim_time_s: num(simRaw.sim_time_s),
    },
    robot,
    camera,
    plan,
    capture,
  };
}

export function normalizePlanParams(raw: unknown): PlanParams | undefined {
  const item = record(raw);
  if (Object.keys(item).length === 0) {
    return undefined;
  }
  const center = vec3(item.center_m);
  const radius = finite(item.radius_m);
  const count = finite(item.count);
  const start = finite(item.start_deg);
  const sweep = finite(item.sweep_deg);
  const elevations = finiteList(item.elevations_deg);
  const roll = finite(item.roll_deg);
  if (
    center == undefined ||
    radius == undefined ||
    count == undefined ||
    start == undefined ||
    sweep == undefined ||
    elevations == undefined ||
    elevations.length === 0
  ) {
    return undefined;
  }
  return {
    center_m: center,
    radius_m: radius,
    count,
    start_deg: start,
    sweep_deg: sweep,
    elevations_deg: elevations,
    roll_deg: roll ?? 0,
  };
}

function normalizeMode(value: unknown): SimMode {
  const modes: SimMode[] = ["idle", "planning", "running", "paused", "done", "error", "homing"];
  return typeof value === "string" && (modes as string[]).includes(value)
    ? (value as SimMode)
    : "unknown";
}

function normalizePlanView(value: unknown, fallbackIndex: number): PlanView {
  const item = record(value);
  return {
    index: num(item.index, fallbackIndex),
    azimuth_deg: num(item.azimuth_deg),
    elevation_deg: num(item.elevation_deg),
    camera_xyz_m: vec3(item.camera_xyz_m) ?? [0, 0, 0],
    ee_xyz_m: vec3(item.ee_xyz_m),
    joints_rad: finiteList(item.joints_rad),
  };
}

function normalizeCaptureView(value: unknown, fallbackIndex: number): CaptureView | undefined {
  const item = record(value);
  if (Object.keys(item).length === 0) {
    return undefined;
  }
  const index = num(item.index, fallbackIndex);
  return {
    index,
    file: str(item.file),
    preview_url: str(item.preview_url) || `/api/views/${index}.jpg`,
    azimuth_deg: num(item.azimuth_deg),
    elevation_deg: num(item.elevation_deg),
    camera_xyz_m: vec3(item.camera_xyz_m) ?? [0, 0, 0],
    residual_m: num(item.residual_m),
    residual_rad: num(item.residual_rad),
  };
}

function normalizeJointLimits(value: unknown): Array<[number, number]> | undefined {
  if (!Array.isArray(value)) {
    return undefined;
  }
  const limits: Array<[number, number]> = [];
  for (const entry of value) {
    const pair = finiteList(entry);
    if (pair != undefined && pair.length === 2) {
      limits.push([pair[0], pair[1]]);
    }
  }
  return limits.length > 0 ? limits : undefined;
}

function record(value: unknown): Record<string, unknown> {
  return typeof value === "object" && value != undefined && !Array.isArray(value)
    ? (value as Record<string, unknown>)
    : {};
}

function finite(value: unknown): number | undefined {
  return typeof value === "number" && Number.isFinite(value) ? value : undefined;
}

function num(value: unknown, fallback = 0): number {
  return finite(value) ?? fallback;
}

function str(value: unknown, fallback = ""): string {
  return typeof value === "string" ? value : fallback;
}

function bool(value: unknown, fallback = false): boolean {
  return typeof value === "boolean" ? value : fallback;
}

function list(value: unknown): unknown[] {
  return Array.isArray(value) ? value : [];
}

function finiteList(value: unknown): number[] | undefined {
  if (!Array.isArray(value)) {
    return undefined;
  }
  const numbers: number[] = [];
  for (const entry of value) {
    if (typeof entry === "number" && Number.isFinite(entry)) {
      numbers.push(entry);
    }
  }
  return numbers;
}

function stringList(value: unknown): string[] {
  if (!Array.isArray(value)) {
    return [];
  }
  return value.filter((entry): entry is string => typeof entry === "string");
}

function vec3(value: unknown): [number, number, number] | undefined {
  const values = finiteList(value);
  if (values == undefined || values.length !== 3) {
    return undefined;
  }
  return [values[0], values[1], values[2]];
}

/* ------------------------------ 表单与格式化 ------------------------------ */

/** 表单内保存原始字符串，允许输入过程中出现空串、负号等中间状态。 */
export type PlanForm = {
  centerX: string;
  centerY: string;
  centerZ: string;
  radius: string;
  count: string;
  start: string;
  sweep: string;
  roll: string;
  elevations: string[];
};

export function planParamsToForm(params: PlanParams): PlanForm {
  return {
    centerX: formatParamNumber(params.center_m[0]),
    centerY: formatParamNumber(params.center_m[1]),
    centerZ: formatParamNumber(params.center_m[2]),
    radius: formatParamNumber(params.radius_m),
    count: formatParamNumber(params.count),
    start: formatParamNumber(params.start_deg),
    sweep: formatParamNumber(params.sweep_deg),
    roll: formatParamNumber(params.roll_deg),
    elevations: params.elevations_deg.map(formatParamNumber),
  };
}

export function formsEqual(a: PlanForm, b: PlanForm): boolean {
  return (
    a.centerX === b.centerX &&
    a.centerY === b.centerY &&
    a.centerZ === b.centerZ &&
    a.radius === b.radius &&
    a.count === b.count &&
    a.start === b.start &&
    a.sweep === b.sweep &&
    a.roll === b.roll &&
    a.elevations.length === b.elevations.length &&
    a.elevations.every((value, index) => value === b.elevations[index])
  );
}

export type PlanFormResult = {
  params?: PlanParams;
  errors: string[];
};

export function parsePlanForm(form: PlanForm): PlanFormResult {
  const errors: string[] = [];
  const read = (label: string, raw: string): number | undefined => {
    const text = raw.trim();
    if (text === "") {
      errors.push(`${label}不能为空`);
      return undefined;
    }
    const value = Number(text);
    if (!Number.isFinite(value)) {
      errors.push(`${label}不是有效数字`);
      return undefined;
    }
    return value;
  };

  const centerX = read("目标中心 X", form.centerX);
  const centerY = read("目标中心 Y", form.centerY);
  const centerZ = read("目标中心 Z", form.centerZ);
  const radius = read("半径", form.radius);
  if (radius != undefined && radius <= 0) {
    errors.push("半径必须大于 0");
  }
  const count = read("每层张数", form.count);
  if (count != undefined && (!Number.isInteger(count) || count < 1)) {
    errors.push("每层张数必须是正整数");
  }
  const start = read("起始角", form.start);
  const sweep = read("扫掠角", form.sweep);
  const roll = read("滚转", form.roll);
  if (form.elevations.length === 0) {
    errors.push("至少保留一层仰角");
  }
  const elevations = form.elevations.map((raw, index) => read(`第 ${index + 1} 层仰角`, raw));
  const elevationValues = elevations.filter((value): value is number => value != undefined);
  const complete =
    centerX != undefined &&
    centerY != undefined &&
    centerZ != undefined &&
    radius != undefined &&
    count != undefined &&
    start != undefined &&
    sweep != undefined &&
    roll != undefined &&
    elevationValues.length === form.elevations.length;

  if (errors.length > 0 || !complete) {
    return { errors: errors.length > 0 ? errors : ["参数不完整"] };
  }
  return {
    params: {
      center_m: [centerX, centerY, centerZ],
      radius_m: radius,
      count,
      start_deg: start,
      sweep_deg: sweep,
      elevations_deg: elevationValues,
      roll_deg: roll,
    },
    errors: [],
  };
}

export function paramsEqual(a: PlanParams, b: PlanParams | undefined): boolean {
  if (b == undefined) {
    return false;
  }
  const close = (x: number, y: number) => Math.abs(x - y) <= 1e-6;
  return (
    a.center_m.every((value, index) => close(value, b.center_m[index])) &&
    close(a.radius_m, b.radius_m) &&
    close(a.count, b.count) &&
    close(a.start_deg, b.start_deg) &&
    close(a.sweep_deg, b.sweep_deg) &&
    close(a.roll_deg, b.roll_deg) &&
    a.elevations_deg.length === b.elevations_deg.length &&
    a.elevations_deg.every((value, index) => close(value, b.elevations_deg[index]))
  );
}

export type PlanParamAdoption = {
  /** 实际生效、应写回表单与配置的规划参数。 */
  params: PlanParams;
  /** 是否采纳了服务端 plan.params（要求 plan.valid 为 true 且 params 已给出）。 */
  adopted: boolean;
  /** 服务端生效参数与请求参数不同，即后端自动调整过半径/仰角等。 */
  adjusted: boolean;
};

/**
 * 规划完成后决定采纳哪组参数：后端若自动回退到其他半径/仰角，会通过 /api/state
 * 返回生效的 plan.params；此时以服务端为准，避免表单仍显示不可达的请求值，
 * 也避免「开始执行」再按旧参数重新规划。服务端未给出有效 plan.params 时保留请求参数。
 */
export function adoptEffectivePlanParams(
  requested: PlanParams,
  plan: Pick<PlanState, "valid" | "params"> | undefined,
): PlanParamAdoption {
  if (plan?.valid === true && plan.params != undefined) {
    return {
      params: plan.params,
      adopted: true,
      adjusted: !paramsEqual(requested, plan.params),
    };
  }
  return { params: requested, adopted: false, adjusted: false };
}

/** 规划成功后反馈给用户的文案；后端自动调整参数时带出其说明。 */
export function planFeedback(message: string, adjusted: boolean): string {
  const text = message.trim();
  if (adjusted) {
    return text !== "" ? `${text}（已采用生效规划参数）` : "已自动调整规划参数并采用";
  }
  return text !== "" ? text : "轨迹已规划";
}

/** 「规划后自动开始」成功时反馈给用户的文案，保留开始命令与调整说明。 */
export function autoStartFeedback(
  startMessage: string,
  planMessage: string,
  adjusted: boolean,
): string {
  const startText = startMessage.trim() !== "" ? startMessage.trim() : "已开始自动采集";
  if (!adjusted) {
    return startText;
  }
  const note = planMessage.trim() !== "" ? planMessage.trim() : "规划参数已自动调整";
  return `${startText}（${note}）`;
}

export function formatParamNumber(value: number): string {
  if (!Number.isFinite(value)) {
    return "";
  }
  const rounded = Math.round(value * 1e6) / 1e6;
  return rounded.toFixed(6).replace(/\.?0+$/, "") || "0";
}

/** 角度展示：整数不带小数，其余保留一位。 */
export function formatAngleDeg(value: number): string {
  if (!Number.isFinite(value)) {
    return "—";
  }
  const rounded = Math.round(value * 10) / 10;
  return `${Number.isInteger(rounded) ? rounded.toFixed(0) : rounded.toFixed(1)}°`;
}

export function formatResidualMm(value: number): string {
  if (!Number.isFinite(value)) {
    return "—";
  }
  return `${(value * 1000).toFixed(2)} mm`;
}

export function formatResidualDeg(value: number): string {
  if (!Number.isFinite(value)) {
    return "—";
  }
  return `${((value * 180) / Math.PI).toFixed(2)}°`;
}

export function formatMeters(values: [number, number, number]): string {
  return values.map((value) => value.toFixed(3)).join(" / ");
}
