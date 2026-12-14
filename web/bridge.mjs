import { spawn, execFile } from "node:child_process";
import { promisify, parseArgs } from "node:util";
import { readFile, open } from "node:fs/promises";
import { join } from "node:path";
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
    port: { type: "string", default: "8765" },
    host: { type: "string", default: "127.0.0.1" },
    once: { type: "boolean" },
    help: { type: "boolean" },
  },
});
if (opts.help || !opts.calibration || (opts.once && !opts.record)) {
  console.log(
    "node bridge.mjs --calibration FILE [--view DIR | --capture BIN --can can0] [--urdf FILE] [--host 127.0.0.1] [--port 8765] [--record FILE.mcap [--once]]",
  );
  process.exit(opts.help ? 0 : 2);
}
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
const urdf = opts.urdf ? await readFile(opts.urdf, "utf8") : undefined;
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
  "/armgs/color": schemas.CompressedImage,
  "/armgs/depth": schemas.RawImage,
  "/armgs/intrinsics": schemas.CameraCalibration,
  "/armgs/pick": custom,
  "/armgs/tf": schemas.FrameTransform,
  "/armgs/points": schemas.PointCloud,
  ...(urdf
    ? {
        "/robot_description": {
          title: "std_msgs/String",
          type: "object",
          properties: { data: { type: "string" } },
        },
      }
    : {}),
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
    { zlib: { level: 1 } },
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
let child;
/**
 * 采集进程遇到偶发失败会自己退出（CAN 反馈缺失、首帧未对齐等）。
 * 这里把它看护起来：只要不是主动停止，就重启并继续输出，
 * 让上位机的数据流不会因为一次瞬时故障中断。
 */
async function* live() {
  let failures = 0;
  let sample = 0;
  while (!stop) {
    child = spawn(opts.capture, ["--can", opts.can], {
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
        failures = 0;
        yield messages(
          camera,
          pose,
          Buffer.from(rgb),
          Buffer.from(depth),
          sample++ % POINT_EVERY === 0,
        );
      }
    } catch (err) {
      // 采集进程被中断时最后一条 CBOR 可能不完整，按「流中断」处理并重启。
      if (stop) return;
      console.error("采集流中断:", err?.message ?? err);
    }
    if (stop) return;
    if (failure) throw failure;
    if (++failures > 5) throw Error("Telemetry source keeps stopping");
    console.error("采集进程退出，1 秒后重启");
    await delay(1000);
  }
}
const source = live();
const session = { name: "ArmGS", sessionId: new Date().toISOString() };
const negotiator = new FoxgloveServer(session);
const clients = new Map();
const file = opts.record && (await open(opts.record, "wx"));
const writer =
  file && new McapWriter({ writable: new FileHandleWritable(file) });
const channels = new Map();
let ws,
  stop = false,
  started = false;
process.on("SIGINT", () => {
  stop = true;
  child?.kill();
});
process.on("SIGTERM", () => {
  stop = true;
  child?.kill();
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
    ws = new WebSocketServer({
      host: opts.host,
      port: Number(opts.port),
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
    ws.on("listening", () => {
      const { address, port } = ws.address();
      const shown = address.includes(":") ? `[${address}]` : address;
      console.log(`Lichtblick ws://${shown}:${port}`);
    });
  }
  let sequence = 0,
    still;
  while (!stop) {
    const frame =
      still ??
      (opts.view ? await snapshot(opts.view) : (await source.next()).value);
    if (stop) break;
    if (opts.view) still = frame;
    // Decide once per RGB-D group. Slow viewers skip complete groups without
    // affecting the MCAP writer or forcing other viewers to reconnect.
    const ready = [];
    for (const [client, peer] of clients) {
      if (client.readyState === client.OPEN && client.bufferedAmount < 1024 * 1024) {
        ready.push(peer);
      }
    }
    const ms = Date.now(),
      time = BigInt(ms) * 1000000n;
    const timestamp = {
      sec: Math.floor(ms / 1000),
      nsec: (ms % 1000) * 1000000,
    };
    for (const [topic, msg] of Object.entries(frame)) {
      const { channelId } = channels.get(topic);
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
      if (writer && (!still || sequence === 0))
        await writer.addMessage({
          channelId,
          sequence,
          logTime: time,
          publishTime: time,
          data,
        });
    }
    if (opts.once) break;
    ++sequence;
    if (still) await delay(1000);
  }
} finally {
  child?.kill();
  ws?.clients.forEach((c) => c.terminate());
  ws?.close();
  try {
    if (started) await writer.end();
  } finally {
    await file?.close();
  }
}
