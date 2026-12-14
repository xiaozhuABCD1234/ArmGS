import assert from "node:assert/strict";
import test from "node:test";
import {
  ApiError,
  CONNECT_ERROR_MESSAGE,
  DEFAULT_PLAN_PARAMS,
  MODE_LABELS,
  adoptEffectivePlanParams,
  autoStartFeedback,
  cacheBustedUrl,
  deriveApiBase,
  errorMessage,
  formatAngleDeg,
  formatMeters,
  formatParamNumber,
  formatResidualDeg,
  formatResidualMm,
  formsEqual,
  normalizePlanParams,
  normalizeSimState,
  paramsEqual,
  parsePlanForm,
  planFeedback,
  planParamsToForm,
  resolveAssetUrl,
} from "../src/panels/sim/api.ts";

test("默认规划参数与真实默认值一致", () => {
  assert.deepEqual(DEFAULT_PLAN_PARAMS, {
    center_m: [0.32, 0, 0.1],
    radius_m: 0.16,
    count: 8,
    start_deg: 158,
    sweep_deg: 44,
    elevations_deg: [50, 60, 70],
    roll_deg: 0,
  });
  assert.equal(DEFAULT_PLAN_PARAMS.center_m[2], 0.1);
  assert.equal(MODE_LABELS.unknown, "未知状态");
});

test("deriveApiBase：同源 8765 直接使用页面 origin", () => {
  assert.equal(
    deriveApiBase({
      search: "",
      origin: "http://127.0.0.1:8765",
      protocol: "http:",
      hostname: "127.0.0.1",
      port: "8765",
    }),
    "http://127.0.0.1:8765",
  );
  assert.equal(
    deriveApiBase({
      search: "",
      origin: "http://192.168.1.5:8765",
      protocol: "http:",
      hostname: "192.168.1.5",
      port: "8765",
    }),
    "http://192.168.1.5:8765",
  );
});

test("deriveApiBase：?api= 指定绝对地址、相对路径并去除末尾 /api", () => {
  assert.equal(deriveApiBase({ search: "?api=http://host:9000/api" }), "http://host:9000");
  assert.equal(deriveApiBase({ search: "?api=http://host:9000/api/" }), "http://host:9000");
  assert.equal(deriveApiBase({ search: "?api=127.0.0.1:9000" }), "http://127.0.0.1:9000");
  assert.equal(
    deriveApiBase({ search: "?api=/proxy/api", origin: "http://127.0.0.1:8090" }),
    "http://127.0.0.1:8090/proxy",
  );
  assert.equal(
    deriveApiBase({ search: "?api=/proxy/api", origin: "http://127.0.0.1:8765" }),
    "http://127.0.0.1:8765/proxy",
  );
});

test("deriveApiBase：?api= 会把 ws/wss 转成 http/https 并去除末尾斜杠", () => {
  assert.equal(deriveApiBase({ search: "?api=ws://127.0.0.1:8765/api" }), "http://127.0.0.1:8765");
  assert.equal(deriveApiBase({ search: "?api=wss://sim.example.com/api/" }), "https://sim.example.com");
});

test("deriveApiBase：?connect= 支持完整 ws 地址、仅主机名与指定端口", () => {
  assert.equal(deriveApiBase({ search: "?connect=ws://host:8765" }), "http://host:8765");
  assert.equal(deriveApiBase({ search: "?connect=wss://host:8765" }), "https://host:8765");
  assert.equal(deriveApiBase({ search: "?connect=localhost" }), "http://localhost:8765");
  assert.equal(deriveApiBase({ search: "?connect=192.168.1.20:9000" }), "http://192.168.1.20:9000");
  assert.equal(deriveApiBase({ search: "?connect=host:9000" }), "http://host:9000");
});

test("deriveApiBase：开发服务器 8090 回退 8765，https 保持 https", () => {
  assert.equal(
    deriveApiBase({
      search: "",
      origin: "http://localhost:8090",
      protocol: "http:",
      hostname: "localhost",
      port: "8090",
    }),
    "http://localhost:8765",
  );
  assert.equal(
    deriveApiBase({
      search: "",
      origin: "http://127.0.0.1:8090",
      protocol: "http:",
      hostname: "127.0.0.1",
      port: "8090",
    }),
    "http://127.0.0.1:8765",
  );
  assert.equal(
    deriveApiBase({
      search: "",
      origin: "https://sim.example.com",
      protocol: "https:",
      hostname: "sim.example.com",
      port: "",
    }),
    "https://sim.example.com",
  );
  assert.equal(
    deriveApiBase({
      search: "",
      origin: "https://sim.example.com:8443",
      protocol: "https:",
      hostname: "sim.example.com",
      port: "8443",
    }),
    "https://sim.example.com:8443",
  );
});

test("deriveApiBase：?api= 优先于 ?connect=，空白参数被忽略", () => {
  assert.equal(
    deriveApiBase({ search: "?api=http://a:1&connect=ws://b:2" }),
    "http://a:1",
  );
  assert.equal(
    deriveApiBase({ search: "?api=%20%20&connect=ws://b:2" }),
    "http://b:2",
  );
  assert.equal(
    deriveApiBase({
      search: "?api=",
      origin: "http://localhost:8090",
      protocol: "http:",
      hostname: "localhost",
      port: "8090",
    }),
    "http://localhost:8765",
  );
});

test("normalizeSimState：合法最小状态补齐默认值", () => {
  const state = normalizeSimState({ sim: { mode: "idle" } });
  assert.deepEqual(state, {
    server_time_ms: 0,
    sim: {
      mode: "idle",
      stage: "",
      message: "",
      error: "",
      progress: { waypoint: 0, waypoints: 0, capture: 0, captures: 0 },
      sim_time_s: 0,
    },
    robot: undefined,
    camera: { width: 848, height: 530, url: "/api/camera.jpg" },
    plan: {
      valid: false,
      params: undefined,
      views: [],
      waypoint_count: 0,
      capture_count: 0,
      reachable: false,
      error: "",
    },
    capture: {
      active: false,
      paused: false,
      done: false,
      dataset_dir: "",
      captured: 0,
      total: 0,
      views: [],
    },
  });
});

test("normalizeSimState：完整状态保留字段并归一化视图与机器人", () => {
  const state = normalizeSimState({
    server_time_ms: 12345,
    sim: {
      mode: "running",
      stage: "capturing",
      message: "采集中",
      error: "",
      progress: { waypoint: 2, waypoints: 6, capture: 3, captures: 8 },
      sim_time_s: 1.5,
    },
    robot: {
      model: "piper",
      joint_names: ["j1", "j2", 7],
      joints_rad: [0.1, 0.2, "bad", 0.3],
      joint_limits_rad: [[-1, 1], [0], "x", [2, 3], [1, 2, 3]],
      ee: { xyz_m: [0.1, 0.2, 0.3], rpy_rad: [0.1, 0.2] },
    },
    camera: { width: 848, height: 530, url: "/api/camera.jpg" },
    plan: {
      valid: true,
      params: {
        center_m: [0.32, 0, 0.1],
        radius_m: 0.16,
        count: 8,
        start_deg: 158,
        sweep_deg: 44,
        elevations_deg: [45, 57, 69],
      },
      views: [
        {
          index: 3,
          azimuth_deg: 12,
          elevation_deg: 57,
          camera_xyz_m: [0.1, 0.2, 0.3],
          ee_xyz_m: [0.4, 0.5, 0.6],
          joints_rad: [0.1, 0.2],
        },
        { azimuth_deg: 30, camera_xyz_m: [1, 2] },
      ],
      waypoint_count: 8,
      capture_count: 8,
      reachable: true,
      error: "",
    },
    capture: {
      active: true,
      paused: false,
      done: false,
      dataset_dir: "/tmp/ds",
      captured: 2,
      total: 8,
      views: [
        {
          index: 1,
          file: "view_000.jpg",
          preview_url: "",
          azimuth_deg: 12,
          elevation_deg: 57,
          camera_xyz_m: [0.1, 0.2, 0.3],
          residual_m: 0.001,
          residual_rad: 0.002,
        },
        {},
        { index: 5, azimuth_deg: 20 },
        { azimuth_deg: 33 },
      ],
    },
  });

  assert.equal(state.server_time_ms, 12345);
  assert.equal(state.sim.mode, "running");
  assert.equal(state.sim.stage, "capturing");
  assert.equal(state.sim.message, "采集中");
  assert.deepEqual(state.sim.progress, { waypoint: 2, waypoints: 6, capture: 3, captures: 8 });
  assert.equal(state.sim.sim_time_s, 1.5);

  assert.deepEqual(state.robot, {
    model: "piper",
    joint_names: ["j1", "j2"],
    joints_rad: [0.1, 0.2, 0.3],
    joint_limits_rad: [[-1, 1], [2, 3]],
    ee_xyz_m: [0.1, 0.2, 0.3],
    ee_rpy_rad: undefined,
  });

  assert.deepEqual(state.plan.params, {
    center_m: [0.32, 0, 0.1],
    radius_m: 0.16,
    count: 8,
    start_deg: 158,
    sweep_deg: 44,
    elevations_deg: [45, 57, 69],
    roll_deg: 0,
  });
  assert.equal(state.plan.valid, true);
  assert.equal(state.plan.reachable, true);
  assert.equal(state.plan.waypoint_count, 8);
  assert.equal(state.plan.capture_count, 8);
  assert.equal(state.plan.views.length, 2);
  assert.deepEqual(state.plan.views[0], {
    index: 3,
    azimuth_deg: 12,
    elevation_deg: 57,
    camera_xyz_m: [0.1, 0.2, 0.3],
    ee_xyz_m: [0.4, 0.5, 0.6],
    joints_rad: [0.1, 0.2],
  });
  assert.deepEqual(state.plan.views[1], {
    index: 2,
    azimuth_deg: 30,
    elevation_deg: 0,
    camera_xyz_m: [0, 0, 0],
    ee_xyz_m: undefined,
    joints_rad: undefined,
  });

  assert.equal(state.capture.active, true);
  assert.equal(state.capture.paused, false);
  assert.equal(state.capture.done, false);
  assert.equal(state.capture.dataset_dir, "/tmp/ds");
  assert.equal(state.capture.captured, 2);
  assert.equal(state.capture.total, 8);
  assert.equal(state.capture.views.length, 3);
  assert.deepEqual(state.capture.views[0], {
    index: 1,
    file: "view_000.jpg",
    preview_url: "/api/views/1.jpg",
    azimuth_deg: 12,
    elevation_deg: 57,
    camera_xyz_m: [0.1, 0.2, 0.3],
    residual_m: 0.001,
    residual_rad: 0.002,
  });
  // 空对象被过滤；未给 index 的视角按原列表位置回退编号。
  assert.deepEqual(state.capture.views[1], {
    index: 5,
    file: "",
    preview_url: "/api/views/5.jpg",
    azimuth_deg: 20,
    elevation_deg: 0,
    camera_xyz_m: [0, 0, 0],
    residual_m: 0,
    residual_rad: 0,
  });
  assert.deepEqual(state.capture.views[2], {
    index: 4,
    file: "",
    preview_url: "/api/views/4.jpg",
    azimuth_deg: 33,
    elevation_deg: 0,
    camera_xyz_m: [0, 0, 0],
    residual_m: 0,
    residual_rad: 0,
  });
});

test("normalizeSimState：非对象响应与缺少 sim 字段抛 ApiError", () => {
  for (const raw of [null, undefined, [], 42, true, "text"]) {
    assert.throws(() => normalizeSimState(raw), (error) => {
      assert.ok(error instanceof ApiError);
      assert.equal(error.message, "控制状态响应格式异常");
      return true;
    });
  }
  for (const raw of [{}, { sim: null }, { sim: {} }, { plan: {}, capture: {} }]) {
    assert.throws(() => normalizeSimState(raw), (error) => {
      assert.ok(error instanceof ApiError);
      assert.equal(error.message, "控制状态响应缺少 sim 字段");
      return true;
    });
  }
});

test("normalizeSimState：缺省或无效 plan 参数归为 undefined，reachable 默认跟随 valid", () => {
  const missingParams = normalizeSimState({ sim: { mode: "idle" }, plan: { valid: true } }).plan;
  assert.equal(missingParams.valid, true);
  assert.equal(missingParams.params, undefined);
  assert.equal(missingParams.reachable, true);

  const invalidReachable = normalizeSimState({ sim: { mode: "idle" }, plan: { reachable: true } }).plan;
  assert.equal(invalidReachable.valid, false);
  assert.equal(invalidReachable.reachable, true);

  const base = {
    center_m: [0.32, 0, 0.1],
    radius_m: 0.16,
    count: 8,
    start_deg: 158,
    sweep_deg: 44,
    elevations_deg: [45, 57, 69],
    roll_deg: 0,
  };
  for (const broken of [
    null,
    [],
    { ...base, center_m: [0.32, 0] },
    { ...base, radius_m: undefined },
    { ...base, count: "8" },
    { ...base, start_deg: null },
    { ...base, sweep_deg: NaN },
    { ...base, elevations_deg: [] },
    { ...base, elevations_deg: undefined },
  ]) {
    assert.equal(normalizePlanParams(broken), undefined);
  }

  const filtered = normalizePlanParams({
    ...base,
    sweep_deg: undefined,
    sweep: 44,
  });
  assert.equal(filtered, undefined);
  // elevations 中的非数字会被过滤；roll_deg 缺省回退 0。
  const partial = normalizePlanParams({
    center_m: [0.32, 0, 0.1],
    radius_m: 0.16,
    count: 8,
    start_deg: 158,
    sweep_deg: 44,
    elevations_deg: [45, "x", 57, NaN],
  });
  assert.deepEqual(partial, {
    center_m: [0.32, 0, 0.1],
    radius_m: 0.16,
    count: 8,
    start_deg: 158,
    sweep_deg: 44,
    elevations_deg: [45, 57],
    roll_deg: 0,
  });
  // roll_deg 显式给出时保留；非有限值回退 0。
  assert.equal(normalizePlanParams({ ...base, roll_deg: 12.5 }).roll_deg, 12.5);
  assert.equal(normalizePlanParams({ ...base, roll_deg: Infinity }).roll_deg, 0);
});

test("normalizeSimState：robot 缺省为 undefined，字段缺失时安全回退", () => {
  assert.equal(normalizeSimState({ sim: { mode: "idle" }, robot: {} }).robot, undefined);
  assert.equal(normalizeSimState({ sim: { mode: "idle" }, robot: null }).robot, undefined);
  assert.equal(normalizeSimState({ sim: { mode: "idle" }, robot: [] }).robot, undefined);
  const robot = normalizeSimState({ sim: { mode: "idle" }, robot: { model: "piper" } }).robot;
  assert.deepEqual(robot, {
    model: "piper",
    joint_names: [],
    joints_rad: [],
    joint_limits_rad: undefined,
    ee_xyz_m: undefined,
    ee_rpy_rad: undefined,
  });
  // joint_limits_rad 全部无效时也归为 undefined。
  const badLimits = normalizeSimState({
    sim: { mode: "idle" },
    robot: { model: "piper", joint_limits_rad: [[0], "x", [1, 2, 3]] },
  }).robot;
  assert.equal(badLimits?.joint_limits_rad, undefined);
});

test("normalizeSimState：非法 mode 归为 unknown，全部合法 mode 原样保留", () => {
  const modes = ["idle", "planning", "running", "paused", "done", "error", "homing"];
  for (const mode of modes) {
    assert.equal(normalizeSimState({ sim: { mode } }).sim.mode, mode);
  }
  assert.equal(normalizeSimState({ sim: { mode: "unknown" } }).sim.mode, "unknown");
  for (const mode of ["RUNNING", "bogus", "", 42, null, undefined, {}]) {
    assert.equal(normalizeSimState({ sim: { mode } }).sim.mode, "unknown");
  }
});

test("normalizeSimState：相机与数字字段的非法值回退默认值", () => {
  const state = normalizeSimState({
    server_time_ms: NaN,
    sim: { mode: "idle", progress: { waypoint: Infinity, waypoints: -1, capture: "3" }, sim_time_s: NaN },
    camera: { width: -1, height: "big", url: "" },
  });
  assert.equal(state.server_time_ms, 0);
  assert.deepEqual(state.sim.progress, { waypoint: 0, waypoints: -1, capture: 0, captures: 0 });
  assert.equal(state.sim.sim_time_s, 0);
  assert.deepEqual(state.camera, { width: 848, height: 530, url: "/api/camera.jpg" });
});

test("planParamsToForm / parsePlanForm：默认参数往返一致", () => {
  const form = planParamsToForm(DEFAULT_PLAN_PARAMS);
  assert.deepEqual(form, {
    centerX: "0.32",
    centerY: "0",
    centerZ: "0.1",
    radius: "0.16",
    count: "8",
    start: "158",
    sweep: "44",
    roll: "0",
    elevations: ["50", "60", "70"],
  });
  assert.equal(formsEqual(form, planParamsToForm(DEFAULT_PLAN_PARAMS)), true);
  assert.equal(formsEqual(form, planParamsToForm({ ...DEFAULT_PLAN_PARAMS, count: 9 })), false);
  const result = parsePlanForm(form);
  assert.deepEqual(result.errors, []);
  assert.deepEqual(result.params, DEFAULT_PLAN_PARAMS);
  assert.equal(paramsEqual(DEFAULT_PLAN_PARAMS, result.params), true);
  // 表单原始字符串允许空白，解析时裁剪。
  const spaced = parsePlanForm({
    ...form,
    centerX: " 0.32 ",
    radius: " 0.16 ",
    count: " 8.0 ",
    elevations: [" 50 ", "60", "70"],
  });
  assert.deepEqual(spaced.errors, []);
  assert.deepEqual(spaced.params, DEFAULT_PLAN_PARAMS);
});

test("parsePlanForm：空表单逐项报错", () => {
  const result = parsePlanForm({
    centerX: "",
    centerY: "",
    centerZ: "",
    radius: "",
    count: "",
    start: "",
    sweep: "",
    roll: "",
    elevations: [],
  });
  assert.equal(result.params, undefined);
  assert.deepEqual(result.errors, [
    "目标中心 X不能为空",
    "目标中心 Y不能为空",
    "目标中心 Z不能为空",
    "半径不能为空",
    "每层张数不能为空",
    "起始角不能为空",
    "扫掠角不能为空",
    "滚转不能为空",
    "至少保留一层仰角",
  ]);
});

test("parsePlanForm：非数字、半径 <=0、count 非正整数与仰角校验", () => {
  const base = planParamsToForm(DEFAULT_PLAN_PARAMS);
  const parse = (patch) => parsePlanForm({ ...base, ...patch });

  const nonNumber = parse({ centerX: "1,2", radius: "abc" });
  assert.equal(nonNumber.params, undefined);
  assert.deepEqual(nonNumber.errors, ["目标中心 X不是有效数字", "半径不是有效数字"]);

  for (const radius of ["0", "-0.5", " -0.16 "]) {
    const result = parse({ radius });
    assert.equal(result.params, undefined);
    assert.deepEqual(result.errors, ["半径必须大于 0"]);
  }

  for (const count of ["2.5", "0", "-1", "1.0001"]) {
    const result = parse({ count });
    assert.equal(result.params, undefined);
    assert.deepEqual(result.errors, ["每层张数必须是正整数"]);
  }

  const emptyElevation = parse({ elevations: ["45", ""] });
  assert.equal(emptyElevation.params, undefined);
  assert.deepEqual(emptyElevation.errors, ["第 2 层仰角不能为空"]);

  const badElevation = parse({ elevations: ["45", "x", "69"] });
  assert.equal(badElevation.params, undefined);
  assert.deepEqual(badElevation.errors, ["第 2 层仰角不是有效数字"]);

  const noElevations = parse({ elevations: [] });
  assert.equal(noElevations.params, undefined);
  assert.deepEqual(noElevations.errors, ["至少保留一层仰角"]);

  const infinite = parse({ start: "Infinity" });
  assert.equal(infinite.params, undefined);
  assert.deepEqual(infinite.errors, ["起始角不是有效数字"]);
});

test("paramsEqual：容差内相等，缺省/超差/长度不一致均不等", () => {
  const base = DEFAULT_PLAN_PARAMS;
  assert.equal(paramsEqual(base, { ...base, center_m: [...base.center_m], elevations_deg: [...base.elevations_deg] }), true);
  assert.equal(paramsEqual(base, { ...base, radius_m: 0.1600005 }), true);
  assert.equal(paramsEqual(base, { ...base, count: 8.0000005 }), true);
  assert.equal(paramsEqual(base, undefined), false);
  assert.equal(paramsEqual(base, { ...base, radius_m: 0.160002 }), false);
  assert.equal(paramsEqual(base, { ...base, center_m: [0.32, 0, 0.100002] }), false);
  assert.equal(paramsEqual(base, { ...base, start_deg: 158.001 }), false);
  assert.equal(paramsEqual(base, { ...base, sweep_deg: 44.001 }), false);
  assert.equal(paramsEqual(base, { ...base, roll_deg: 0.001 }), false);
  assert.equal(paramsEqual(base, { ...base, elevations_deg: [45, 57] }), false);
  assert.equal(paramsEqual(base, { ...base, elevations_deg: [45, 57, 69.001] }), false);
  assert.equal(paramsEqual(base, { ...base, elevations_deg: [45, 57, 69, 80] }), false);
});

test("formatParamNumber：整数、小数、极小值与非法值", () => {
  assert.equal(formatParamNumber(0), "0");
  assert.equal(formatParamNumber(-0), "0");
  assert.equal(formatParamNumber(0.32), "0.32");
  assert.equal(formatParamNumber(0.1), "0.1");
  assert.equal(formatParamNumber(158), "158");
  assert.equal(formatParamNumber(100), "100");
  assert.equal(formatParamNumber(2.5), "2.5");
  assert.equal(formatParamNumber(-0.5), "-0.5");
  assert.equal(formatParamNumber(0.000001), "0.000001");
  assert.equal(formatParamNumber(0.0000014), "0.000001");
  assert.equal(formatParamNumber(1e-7), "0");
  assert.equal(formatParamNumber(123.4567891), "123.456789");
  assert.equal(formatParamNumber(NaN), "");
  assert.equal(formatParamNumber(Infinity), "");
  assert.equal(formatParamNumber(-Infinity), "");
});

test("残留与角度、坐标格式化边界", () => {
  assert.equal(formatResidualMm(0.001), "1.00 mm");
  assert.equal(formatResidualMm(0), "0.00 mm");
  assert.equal(formatResidualMm(0.001234), "1.23 mm");
  assert.equal(formatResidualMm(-0.0005), "-0.50 mm");
  assert.equal(formatResidualMm(0.0000001), "0.00 mm");
  assert.equal(formatResidualMm(NaN), "—");
  assert.equal(formatResidualMm(Infinity), "—");
  assert.equal(formatResidualDeg(Math.PI), "180.00°");
  assert.equal(formatResidualDeg(Math.PI / 2), "90.00°");
  assert.equal(formatResidualDeg(0), "0.00°");
  assert.equal(formatResidualDeg(0.01), "0.57°");
  assert.equal(formatResidualDeg(NaN), "—");
  assert.equal(formatAngleDeg(158), "158°");
  assert.equal(formatAngleDeg(45.0), "45°");
  assert.equal(formatAngleDeg(158.06), "158.1°");
  assert.equal(formatAngleDeg(-30.04), "-30°");
  assert.equal(formatAngleDeg(Infinity), "—");
  assert.equal(formatMeters([0.32, 0, 0.1]), "0.320 / 0.000 / 0.100");
  assert.equal(formatMeters([1, 2, 3]), "1.000 / 2.000 / 3.000");
});

test("resolveAssetUrl：相对路径、绝对地址与协议相对地址", () => {
  assert.equal(resolveAssetUrl("http://127.0.0.1:8765", "/api/camera.jpg"), "http://127.0.0.1:8765/api/camera.jpg");
  assert.equal(resolveAssetUrl("http://127.0.0.1:8765", "/api/views/1.jpg"), "http://127.0.0.1:8765/api/views/1.jpg");
  assert.equal(resolveAssetUrl("http://127.0.0.1:8765", "views/1.jpg"), "http://127.0.0.1:8765/views/1.jpg");
  assert.equal(resolveAssetUrl("http://127.0.0.1:8765/", "views/1.jpg"), "http://127.0.0.1:8765/views/1.jpg");
  assert.equal(resolveAssetUrl("http://127.0.0.1:8765", "  "), "http://127.0.0.1:8765");
  assert.equal(resolveAssetUrl("http://127.0.0.1:8765", "https://cdn.example.com/a.jpg"), "https://cdn.example.com/a.jpg");
  assert.equal(resolveAssetUrl("http://127.0.0.1:8765", "//cdn.example.com/a.jpg"), "http://cdn.example.com/a.jpg");
  assert.equal(resolveAssetUrl("https://sim.example.com", "//cdn.example.com/a.jpg"), "https://cdn.example.com/a.jpg");
  assert.equal(resolveAssetUrl("http://host/api", "/api/views/1.jpg"), "http://host/api/views/1.jpg");
  assert.equal(resolveAssetUrl("/relative", "/a.jpg"), "/relative/a.jpg");
});

test("cacheBustedUrl：追加时间戳并保留查询串与 hash", () => {
  assert.equal(cacheBustedUrl("http://127.0.0.1:8765/api/camera.jpg", 1700000000000), "http://127.0.0.1:8765/api/camera.jpg?t=1700000000000");
  assert.equal(cacheBustedUrl("http://127.0.0.1:8765/api/camera.jpg?w=1", 42), "http://127.0.0.1:8765/api/camera.jpg?w=1&t=42");
  assert.equal(cacheBustedUrl("http://127.0.0.1:8765/api/camera.jpg#v", 7), "http://127.0.0.1:8765/api/camera.jpg?t=7#v");
  assert.equal(cacheBustedUrl("http://127.0.0.1:8765/api/camera.jpg?w=1#v", 7), "http://127.0.0.1:8765/api/camera.jpg?w=1&t=7#v");
  assert.equal(cacheBustedUrl("", 5), "?t=5");
});

test("errorMessage：Error 与任意值转为可展示字符串", () => {
  assert.equal(errorMessage(new Error("boom")), "boom");
  assert.equal(errorMessage(new ApiError("无法连接控制后端")), "无法连接控制后端");
  assert.equal(CONNECT_ERROR_MESSAGE, "无法连接控制后端");
  assert.equal(errorMessage("raw"), "raw");
  assert.equal(errorMessage(42), "42");
  assert.equal(errorMessage(null), "null");
});

test("adoptEffectivePlanParams：优先采纳服务端生效参数并标记是否自动调整", () => {
  const requested = DEFAULT_PLAN_PARAMS;
  const effective = {
    ...requested,
    radius_m: 0.12,
    elevations_deg: [45, 57, 69],
  };
  const adopted = adoptEffectivePlanParams(requested, {
    valid: true,
    params: effective,
  });
  assert.equal(adopted.adopted, true);
  assert.equal(adopted.adjusted, true);
  assert.equal(adopted.params, effective);
  assert.deepEqual(adopted.params, effective);
  // 不修改调用方传入的请求参数。
  assert.deepEqual(requested, DEFAULT_PLAN_PARAMS);

  // 服务端给出相同参数时同样采纳，但不标记为自动调整。
  const same = { ...requested, elevations_deg: [...requested.elevations_deg] };
  const unchanged = adoptEffectivePlanParams(requested, { valid: true, params: same });
  assert.equal(unchanged.adopted, true);
  assert.equal(unchanged.adjusted, false);
  assert.equal(unchanged.params, same);

  // 容差内视为未调整（沿用 paramsEqual 语义）。
  const near = { ...requested, radius_m: 0.1600005 };
  const nearAdopted = adoptEffectivePlanParams(requested, { valid: true, params: near });
  assert.equal(nearAdopted.adopted, true);
  assert.equal(nearAdopted.adjusted, false);

  // 规划无效或服务端未给出 params 时保留请求参数。
  for (const plan of [
    undefined,
    { valid: false, params: effective },
    { valid: true, params: undefined },
    { valid: true },
  ]) {
    const fallback = adoptEffectivePlanParams(requested, plan);
    assert.equal(fallback.adopted, false);
    assert.equal(fallback.adjusted, false);
    assert.equal(fallback.params, requested);
  }
});

test("planFeedback：保留后端说明并在自动调整时标注已采用生效参数", () => {
  assert.equal(planFeedback("轨迹已规划", false), "轨迹已规划");
  assert.equal(planFeedback("", false), "轨迹已规划");
  assert.equal(planFeedback("   ", false), "轨迹已规划");
  assert.equal(
    planFeedback("半径 0.16 不可达，已自动调整", true),
    "半径 0.16 不可达，已自动调整（已采用生效规划参数）",
  );
  assert.equal(planFeedback("", true), "已自动调整规划参数并采用");
});

test("autoStartFeedback：开始成功文案沿用开始消息并附带规划调整说明", () => {
  assert.equal(autoStartFeedback("已开始自动采集", "半径已自动调整", false), "已开始自动采集");
  assert.equal(autoStartFeedback("开始采集", "半径已自动调整", false), "开始采集");
  assert.equal(autoStartFeedback("", "半径已自动调整", false), "已开始自动采集");
  assert.equal(
    autoStartFeedback("已开始自动采集", "半径已自动调整", true),
    "已开始自动采集（半径已自动调整）",
  );
  assert.equal(autoStartFeedback("开始采集", "", true), "开始采集（规划参数已自动调整）");
  assert.equal(
    autoStartFeedback("", "", true),
    "已开始自动采集（规划参数已自动调整）",
  );
});
