import assert from "node:assert/strict";
import test from "node:test";

import { Frames, point, target } from "../src/panels/armgs/pick.ts";

// 手眼矩阵取一个非对称例子（绕 Z 90° + 平移），用于锁定点选元数据契约：
// wrist 是行主序（与 handeye.json 一致），base_camera 是列主序（gl-matrix 用），
// target.json 的 wrist_matrix 必须原样保持行主序，才能被 gs_orbit 接受。
const CALIBRATION = [
  [0, -1, 0, 0.02],
  [1, 0, 0, 0.01],
  [0, 0, 1, 0.05],
  [0, 0, 0, 1],
];

function columnMajor(matrix) {
  const out = [];
  for (let column = 0; column < 4; column++) {
    for (let row = 0; row < 4; row++) {
      out.push(matrix[row][column]);
    }
  }
  return out;
}

function frameFrom({ format = "jpeg", mmPerUnit = 1, raw = 1000 } = {}) {
  const width = 20;
  const height = 10;
  const depth = Buffer.alloc(width * height * 2);
  for (let i = 0; i < width * height; i++) {
    depth.writeUInt16LE(raw, i * 2);
  }
  const messages = {
    color: { format, data: "AA==" },
    depth: {
      width,
      height,
      step: width * 2,
      encoding: "16UC1",
      data: depth.toString("base64"),
    },
    intrinsics: {
      width,
      height,
      K: [100, 0, 5, 0, 100, 5, 0, 0, 1],
    },
    pick: {
      mm_per_unit: mmPerUnit,
      wrist: CALIBRATION.flat(),
      // 测试里末端位姿为单位阵，所以 base_camera 等于 CALIBRATION 的列主序。
      base_camera: columnMajor(CALIBRATION),
    },
  };
  const frames = new Frames();
  let frame;
  for (const [name, message] of Object.entries(messages)) {
    frame =
      frames.push("/armgs/" + name, { ...message, timestamp: { sec: 7, nsec: 0 } }) ?? frame;
  }
  return frame;
}

test("点选接受 JPEG 压缩图，wrist_matrix 原样保持标定矩阵的行主序", () => {
  const frame = frameFrom({ format: "jpeg" });
  assert.ok(frame, "四路同时间戳消息应组成一帧");
  assert.equal(frame.png.type, "image/jpeg");

  const result = target(frame, [[5, 5]]);
  assert.equal(result.schema, "armgs.target/1");
  assert.equal(result.frame, "base");
  assert.equal(result.mode, "surface");
  // 相机光轴 +Z 上的 1 m 点经标定变换后落在基座 (0.02, 0.01, 1.05)。
  const expected = [0.02, 0.01, 1.05];
  expected.forEach((value, index) => {
    // gl-matrix 的点变换结果使用 Float32，保留 1e-6 容差即可。
    assert.ok(Math.abs(result.center_m[index] - value) < 1e-6, `center[${index}]=${result.center_m[index]}`);
  });
  // 必须与 handeye.json 的 matrix 完全一致，而不是它的转置。
  assert.deepEqual(result.wrist_matrix, CALIBRATION);
  assert.notDeepEqual(result.wrist_matrix, CALIBRATION.map((_, index) => CALIBRATION.map((row) => row[index])));
});

test("点选仍接受 PNG，并拒绝未知图像格式与非 16UC1 深度", () => {
  const png = frameFrom({ format: "png" });
  assert.equal(png.png.type, "image/png");
  assert.equal(target(png, [[5, 5]]).mode, "surface");

  assert.throws(() => frameFrom({ format: "webp" }), /不匹配/);
  assert.throws(() => {
    const frames = new Frames();
    const messages = {
      color: { format: "png", data: "AA==" },
      depth: { width: 20, height: 10, step: 40, encoding: "32FC1", data: "AA==" },
      intrinsics: { width: 20, height: 10, K: [100, 0, 5, 0, 100, 5, 0, 0, 1] },
      pick: {
        mm_per_unit: 1,
        wrist: CALIBRATION.flat(),
        base_camera: columnMajor(CALIBRATION),
      },
    };
    for (const [name, message] of Object.entries(messages)) {
      frames.push("/armgs/" + name, { ...message, timestamp: { sec: 1, nsec: 0 } });
    }
  }, /不匹配/);
});

test("毫米换算与两点点选：顶面+桌面取平均高度", () => {
  // 使用较简单的标定：相机坐标直接等于基座坐标（光轴 +Z）。
  const identity = [
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1],
  ];
  const width = 20;
  const height = 10;
  const depth = Buffer.alloc(width * height * 2);
  // 左半部分 1000 mm（顶面），右半部分 800 mm（桌面，更近）。
  for (let i = 0; i < width * height; i++) {
    depth.writeUInt16LE(i % width < 10 ? 1000 : 800, i * 2);
  }
  const messages = {
    color: { format: "jpeg", data: "AA==" },
    depth: { width, height, step: width * 2, encoding: "16UC1", data: depth.toString("base64") },
    intrinsics: { width, height, K: [100, 0, 5, 0, 100, 5, 0, 0, 1] },
    pick: {
      mm_per_unit: 1,
      wrist: identity.flat(),
      base_camera: columnMajor(identity),
    },
  };
  const frames = new Frames();
  let frame;
  for (const [name, message] of Object.entries(messages)) {
    frame =
      frames.push("/armgs/" + name, { ...message, timestamp: { sec: 2, nsec: 0 } }) ?? frame;
  }
  const top = point(frame, [5, 5]);
  const table = point(frame, [15, 5]);
  assert.ok(Math.abs(top[2] - 1) < 1e-6);
  assert.ok(Math.abs(table[2] - 0.8) < 1e-6);
  // 桌面应低于顶面，否则应拒绝。
  assert.throws(() => target(frame, [[15, 5], [5, 5]]), /桌面应低于顶面/);
  const picked = target(frame, [[5, 5], [15, 5]]);
  assert.equal(picked.mode, "top_table");
  assert.ok(Math.abs(picked.center_m[2] - 0.9) < 1e-6);
  assert.deepEqual(picked.wrist_matrix, identity);
});
