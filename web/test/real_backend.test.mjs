import { test } from "node:test";
import assert from "node:assert/strict";
import { chmod, mkdtemp, readFile, rm, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { tmpdir } from "node:os";
import { spawn } from "node:child_process";
import { once } from "node:events";
import {
  DEFAULT_PLAN,
  fallbackCandidates,
  forward,
  normalizePlanParams,
  parsePpm,
  ppmToPng,
} from "../realBackend.mjs";

const root = new URL("../../", import.meta.url).pathname;
const calPath = join(root, "sim/config/handeye.json");
const scenePath = join(root, "examples/scene_dm_nx_doll.json");
const defaultsPath = join(root, "examples/plan_defaults_real.json");

async function writeFakeOrbit(dir) {
  const path = join(dir, "fake_orbit.mjs");
  const source = `#!${process.execPath}
import { mkdir, writeFile } from "node:fs/promises";
import { join } from "node:path";
const args = process.argv.slice(2);
const val = (name) => { const i = args.indexOf(name); return i >= 0 ? args[i + 1] : undefined; };
const all = (name) => args.map((a, i) => (a === name ? args[i + 1] : undefined)).filter((v) => v !== undefined);
const output = val("--output");
const center = args.slice(args.indexOf("--center") + 1, args.indexOf("--center") + 4).map(Number);
const radius = Number(val("--radius"));
const elevations = [Number(val("--elevation")), ...all("--layer").map(Number)];
function ppm(w, h, rgb) {
  const head = Buffer.from("P6\\n" + w + " " + h + "\\n255\\n", "ascii");
  return Buffer.concat([head, Buffer.alloc(w * h * 3, rgb)]);
}
if (args.includes("--execute")) {
  if (process.env.FAKE_ORBIT_SLOW === "1") {
    console.log("Auto start: joint approach");
    console.log("Waypoint 1/3, saved 0");
    process.on("SIGINT", () => { console.error("gs_orbit: interrupted or timed out, no further commands"); process.exit(1); });
    setTimeout(() => process.exit(0), 20000);
  } else {
    console.log("Auto start: joint approach");
    console.log("Waypoint 1/3, saved 0");
    console.log("Waypoint 2/3, saved 1");
    console.log("Waypoint 3/3, saved 2");
    await mkdir(join(output, "session_001/001"), { recursive: true });
    await mkdir(join(output, "session_001/002"), { recursive: true });
    await writeFile(join(output, "session_001/001/color.ppm"), ppm(8, 4, 128));
    await writeFile(join(output, "session_001/002/color.ppm"), ppm(8, 4, 200));
    for (const n of ["001", "002"]) {
      await writeFile(join(output, "session_001", n, "depth.pgm"), Buffer.from("P5\\n8 4\\n255\\n" + "\\0".repeat(32), "binary"));
      await writeFile(join(output, "session_001", n, "pose.csv"), "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us\\n0.2,0.0,0.3,0,0,0,1,2\\n");
      await writeFile(join(output, "session_001", n, "camera.csv"), "width,height,fx,fy,cx,cy,mm_per_unit,color_us,depth_us\\n8,4,10,10,4,2,1,1,1\\n");
    }
    await writeFile(join(output, "transforms.json"), JSON.stringify({ camera_model: "OPENCV", frames: [] }));
    console.log("Saved 2 views");
    process.exit(0);
  }
} else if (args.includes("--home")) {
  console.log("Home: direct");
  console.log("Home reached");
  process.exit(0);
} else if (args.includes("--jog")) {
  console.log("Jog reached");
  process.exit(0);
} else {
  // 预览：请求的第一层仰角为 50 时故意失败，触发后端自动回退。
  if (elevations[0] === 50) {
    console.error("gs_orbit: waypoint 9: IK branch discontinuity");
    process.exit(1);
  }
  const rows = [
    "capture,x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad",
    "1,0.2,0.0,0.3,0,0,0,0.8,1.0,-0.6,-0.9,1.0,1.5",
    "0,0.21,0.0,0.3,0,0,0,0.81,1.0,-0.61,-0.9,1.0,1.51",
    "1,0.22,0.0,0.3,0,0,0,0.82,1.0,-0.62,-0.9,1.0,1.52",
  ];
  console.log(rows.join("\\n"));
  console.error("IK and sampled collision checks passed for 3 waypoints.");
  process.exit(0);
}
`;
  await writeFile(path, source);
  await chmod(path, 0o755);
  return path;
}

async function makeBackend(dir, overrides = {}) {
  const { createRealBackend } = await import("../realBackend.mjs");
  const calibration = JSON.parse(await readFile(calPath, "utf8"));
  const scene = JSON.parse(await readFile(scenePath, "utf8"));
  const defaults = JSON.parse(await readFile(defaultsPath, "utf8"));
  const orbitBin = await writeFakeOrbit(dir);
  const q = [-0.583795, 1.18831, -1.03282, 0.530737, 1.1974, -1.1167];
  let preview;
  const previews = [];
  const backend = createRealBackend({
    orbitBin,
    calibrationPath: calPath,
    calibration,
    scenePath,
    scene,
    can: "can1",
    capturesDir: join(dir, "captures"),
    speedPercent: 10,
    planDefaults: defaults,
    hooks: {
      getJoints: () => q,
      getCamera: () => ({ width: 848, height: 530, fx: 409.5, fy: 409.4, cx: 425.6, cy: 265.7 }),
      setPreviewPng: (png) => {
        preview = png;
      },
      pauseCamera: async () => {},
      resumeCamera: async () => {},
    },
    log: () => {},
    ...overrides,
  });
  return { backend, orbitBin, preview: () => preview, previews };
}

async function waitFor(check, timeoutMs = 5000, interval = 25) {
  const deadline = Date.now() + timeoutMs;
  for (;;) {
    const value = await check();
    if (value) return value;
    if (Date.now() > deadline) throw new Error("timed out waiting for state");
    await new Promise((resolve) => setTimeout(resolve, interval));
  }
}

test("FK 与真机末姿态相机位姿一致", () => {
  const calibration = JSON.parse(requireCal());
  const wrist = mat4Transpose(calibration.matrix.flat());
  const fk = forward([-0.583795, 1.18831, -1.03282, 0.530737, 1.1974, -1.1167], wrist);
  // orbit_real02 最后一个视角：center (0.3699,0.0013,0.17), r 0.17, 仰角 56°, 方位 202°
  assert.ok(Math.hypot(fk.camera.xyz[0] - 0.2818, fk.camera.xyz[1] + 0.0343, fk.camera.xyz[2] - 0.3109) < 0.003);
  assert.ok(Math.hypot(fk.ee.xyz[0] - 0.199, fk.ee.xyz[1] + 0.0801, fk.ee.xyz[2] - 0.3291) < 0.003);
});

import { readFileSync } from "node:fs";
import { mat4 } from "gl-matrix";
function requireCal() {
  return readFileSync(calPath, "utf8");
}
function mat4Transpose(flat) {
  const m = mat4.create();
  // 与 bridge 相同的行主序 -> gl-matrix 列主序转换
  const out = mat4.transpose(mat4.create(), flat);
  return out;
}

test("PPM 解析与 PNG 编码", () => {
  const ppm = Buffer.concat([Buffer.from("P6\n3 2\n255\n", "ascii"), Buffer.from([255, 0, 0, 0, 255, 0, 0, 0, 255, 1, 2, 3, 4, 5, 6, 7, 8, 9])]);
  const parsed = parsePpm(ppm);
  assert.equal(parsed.width, 3);
  assert.equal(parsed.height, 2);
  assert.deepEqual(Array.from(parsed.data.subarray(0, 6)), [255, 0, 0, 0, 255, 0]);
  const png = ppmToPng(parsed);
  assert.deepEqual(Array.from(png.subarray(0, 8)), [137, 80, 78, 71, 13, 10, 26, 10]);
});

test("规划参数校验与自动回退候选", () => {
  assert.throws(() => normalizePlanParams({ ...DEFAULT_PLAN, count: 1 }, DEFAULT_PLAN), /视角数/);
  assert.throws(() => normalizePlanParams({ ...DEFAULT_PLAN, elevations_deg: [50, 51] }, DEFAULT_PLAN), /递增/);
  assert.throws(() => normalizePlanParams({ ...DEFAULT_PLAN, sweep_deg: 0 }, DEFAULT_PLAN), /扫掠角/);
  const requested = normalizePlanParams({ ...DEFAULT_PLAN, center_m: [0.37, 0, 0.17] }, DEFAULT_PLAN);
  const fallbacks = fallbackCandidates(requested);
  assert.ok(fallbacks.length >= 5);
  assert.ok(fallbacks.some((p) => p.elevations_deg.join(",") === "40,48,56"));
  assert.ok(fallbacks.every((p) => p.center_m.join(",") === "0.37,0,0.17" && p.count === requested.count));
});

test("真机后端：规划失败自动回退、执行、回零、点动", { timeout: 20000 }, async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "armgs-real-"));
  t.after(() => rm(dir, { recursive: true, force: true }));
  const { backend, preview } = await makeBackend(dir);
  t.after(() => backend.dispose());
  // 初始状态：参数为真机默认值，plan 无效但可被 UI 采纳；robot FK 可用
  let s = backend.state();
  assert.equal(s.sim.mode, "idle");
  assert.equal(s.plan.valid, false);
  assert.deepEqual(s.plan.params.elevations_deg, [42, 50, 58]);
  assert.ok(s.robot.ee.xyz_m.every(Number.isFinite));
  // 请求 50/60/70 触发 fake 失败，自动回退到 40/48/56
  const planResult = await backend.command({
    cmd: "plan",
    params: { ...DEFAULT_PLAN, center_m: [0.37, 0.0, 0.17] },
  });
  assert.match(planResult.message, /已自动调整/);
  s = backend.state();
  assert.equal(s.plan.valid, true);
  assert.equal(s.plan.waypoint_count, 3);
  assert.equal(s.plan.capture_count, 2);
  assert.deepEqual(s.plan.params.elevations_deg, [40, 48, 56]);
  assert.equal(s.plan.views.length, 2);
  assert.ok(s.plan.views[0].azimuth_deg > 0);
  assert.equal(Buffer.from(backend.planMarkers().data, "base64").length, 3 * 16);
  // 开始采集
  const started = await backend.command({ cmd: "start" });
  assert.match(started.message, /已开始/);
  s = await waitFor(() => {
    const st = backend.state();
    return st.sim.mode === "done" ? st : undefined;
  }, 8000);
  assert.equal(s.capture.captured, 2);
  assert.equal(s.capture.done, true);
  assert.equal(s.capture.views.length, 2);
  assert.match(s.capture.dataset_dir, /real_/);
  assert.ok(s.capture.views[0].residual_m >= 0);
  assert.ok((await backend.viewPreview(1)) != undefined);
  assert.ok((await backend.transforms()) != undefined);
  assert.equal((await backend.viewPreview(9)), undefined);
  // 回零
  await backend.command({ cmd: "home" });
  s = await waitFor(() => {
    const st = backend.state();
    return st.sim.mode === "idle" && st.sim.stage === "已回零（观察位）" ? st : undefined;
  }, 5000);
  assert.equal(s.plan.valid, true);
  // 点动
  await backend.command({ cmd: "jog", joints_rad: [-0.5, 1.1, -1.0, 0.5, 1.1, -1.0] });
  s = await waitFor(() => {
    const st = backend.state();
    return st.sim.mode === "idle" && st.sim.stage === "手动摆位完成" ? st : undefined;
  }, 5000);
  assert.equal(s.sim.stage, "手动摆位完成");
  // 复位
  await backend.command({ cmd: "reset" });
  s = await waitFor(() => {
    const st = backend.state();
    return st.sim.mode === "idle" && st.sim.stage === "已复位（观察位）" ? st : undefined;
  }, 5000);
  assert.equal(s.plan.valid, false);
  assert.equal(s.capture.views.length, 0);
  assert.deepEqual(s.plan.params.elevations_deg, [42, 50, 58]);
});

test("真机后端：停止采集保留已保存视角", { timeout: 15000 }, async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "armgs-real-stop-"));
  t.after(() => rm(dir, { recursive: true, force: true }));
  const { backend } = await makeBackend(dir);
  t.after(() => backend.dispose());
  await backend.command({ cmd: "plan", params: { ...DEFAULT_PLAN, center_m: [0.37, 0.0, 0.17] } });
  process.env.FAKE_ORBIT_SLOW = "1";
  try {
    await backend.command({ cmd: "start" });
    await waitFor(() => backend.state().sim.mode === "running", 4000);
    await waitFor(() => backend.state().capture.active, 2000);
    await backend.command({ cmd: "stop" });
    const s = await waitFor(() => {
      const st = backend.state();
      return st.sim.mode === "idle" && st.sim.stage === "已停止" ? st : undefined;
    }, 6000);
    assert.equal(s.capture.done, false);
    assert.equal(s.capture.active, false);
    assert.match(s.sim.message, /已停止采集/);
  } finally {
    delete process.env.FAKE_ORBIT_SLOW;
  }
});

test("桥接 REST：健康检查、自动回退规划、执行与静态站点", { timeout: 30000 }, async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "armgs-real-http-"));
  t.after(() => rm(dir, { recursive: true, force: true }));
  const orbitBin = await writeFakeOrbit(dir);
  const joints = join(dir, "joints");
  await writeFile(
    joints,
    '#!/bin/sh\nwhile true; do echo \'{"joints":[-0.58,1.19,-1.03,0.53,1.20,-1.12],"can_us":1,"host_us":2}\'; sleep 0.05; done\n',
  );
  await chmod(joints, 0o755);
  const calibration = {
    schema: "armgs.handeye/1",
    mount: "wrist",
    parent_frame: "ee",
    child_frame: "camera",
    units: "m",
    row_major: true,
    matrix: JSON.parse(await readFile(calPath, "utf8")).matrix,
  };
  const cal = join(dir, "cal.json");
  await writeFile(cal, JSON.stringify(calibration));
  const web = join(dir, "web");
  await writeFile(join(dir, "index.html"), "ArmGS test page").catch(() => {});
  const { mkdir } = await import("node:fs/promises");
  await mkdir(web, { recursive: true });
  await writeFile(join(web, "index.html"), "ArmGS test page");
  const child = spawn(
    process.execPath,
    [
      "bridge.mjs",
      "--port",
      "0",
      "--calibration",
      cal,
      "--joints",
      joints,
      "--no-camera",
      "--scene",
      scenePath,
      "--orbit",
      orbitBin,
      "--plan-defaults",
      defaultsPath,
      "--captures-dir",
      join(dir, "captures"),
      "--web-dir",
      web,
      "--host",
      "127.0.0.1",
    ],
    { stdio: ["ignore", "pipe", "inherit"], cwd: new URL("../", import.meta.url).pathname },
  );
  t.after(() => child.kill("SIGKILL"));
  const [line] = await once(child.stdout, "data");
  const wsUrl = String(line).trim().split(" ").at(-1);
  const port = Number(new URL(wsUrl).port);
  const api = "http://127.0.0.1:" + port;
  const health = await (await fetch(api + "/api/health")).json();
  assert.equal(health.ok, true);
  assert.equal(health.service, "armgs_real");
  assert.equal(await (await fetch(api + "/")).text(), "ArmGS test page");
  assert.equal((await fetch(api + "/api/unknown")).status, 404);
  let state = await (await fetch(api + "/api/state")).json();
  assert.equal(state.sim.mode, "idle");
  assert.deepEqual(state.plan.params.elevations_deg, [42, 50, 58]);
  assert.ok(state.robot);
  // 规划（请求 50/60/70，fake 首层 50 失败 → 回退）
  const planRes = await fetch(api + "/api/command", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ cmd: "plan", params: { ...DEFAULT_PLAN, center_m: [0.37, 0.0, 0.17] } }),
  });
  const planBody = await planRes.json();
  assert.equal(planRes.status, 200);
  assert.equal(planBody.ok, true);
  assert.match(planBody.message, /已自动调整/);
  state = await (await fetch(api + "/api/state")).json();
  assert.equal(state.plan.valid, true);
  assert.deepEqual(state.plan.params.elevations_deg, [40, 48, 56]);
  // 执行
  const startRes = await fetch(api + "/api/command", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ cmd: "start" }),
  });
  assert.equal(startRes.status, 200);
  state = await waitFor(async () => {
    const st = await (await fetch(api + "/api/state")).json();
    return st.sim.mode === "done" ? st : undefined;
  }, 8000, 100);
  assert.equal(state.capture.captured, 2);
  assert.equal(state.capture.done, true);
  const view = await fetch(api + "/api/views/1.jpg");
  assert.equal(view.status, 200);
  assert.equal(view.headers.get("content-type"), "image/png");
  assert.deepEqual(Array.from(new Uint8Array(await view.arrayBuffer()).slice(0, 4)), [137, 80, 78, 71]);
  const camera = await fetch(api + "/api/camera.jpg");
  assert.equal(camera.status, 200);
  const transforms = await fetch(api + "/api/dataset/transforms.json");
  assert.equal(transforms.status, 200);
  assert.equal((await transforms.json()).camera_model, "OPENCV");
  // 回零
  const homeRes = await fetch(api + "/api/command", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ cmd: "home" }),
  });
  assert.equal(homeRes.status, 200);
  await waitFor(async () => {
    const st = await (await fetch(api + "/api/state")).json();
    return st.sim.mode === "idle" && st.sim.stage === "已回零（观察位）";
  }, 5000, 100);
  const exited = once(child, "exit");
  child.kill("SIGINT");
  assert.equal((await exited)[0], 0);
});
