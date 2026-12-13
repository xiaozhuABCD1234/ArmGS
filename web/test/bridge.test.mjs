import { Encoder } from "cbor-x";
import { chmod } from "node:fs/promises";
import { test } from "node:test";
import assert from "node:assert/strict";
import { mkdtemp, writeFile, rm, readFile } from "node:fs/promises";
import { join } from "node:path";
import { tmpdir } from "node:os";
import { spawn, execFile } from "node:child_process";
import { once } from "node:events";
import { promisify } from "node:util";
import { McapStreamReader } from "@mcap/core";
import protocol from "@foxglove/ws-protocol";
import WebSocket from "ws";
import { Frames, point, target } from "../src/panels/armgs/pick.ts";

test("点选面板可作为内置面板初始化", async () => {
  const { initArmgsPanel } = await import("../src/panels/armgs/Panel.tsx");
  assert.equal(typeof initArmgsPanel, "function");
});
test(
  "Foxglove subscription, MCAP, RGB-D selection and orbit preview",
  { timeout: 15000 },
  async (t) => {
    const dir = await mkdtemp(join(tmpdir(), "armgs-test-"));
    t.after(() => rm(dir, { recursive: true, force: true }));
    const write = (name, data) => writeFile(join(dir, name), data);
    const calibration = {
      schema: "armgs.handeye/1",
      mount: "wrist",
      parent_frame: "ee",
      child_frame: "camera",
      units: "m",
      row_major: true,
      matrix: [
        [1, 0, 0, 0.01],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1],
      ],
      created_utc: "2026-01-01T00:00:00Z",
      stats: {
        views: 4,
        matches: 100,
        iterations: 3,
        rmse_m: 0.001,
        condition: 2,
      },
      input: { root: "test", sessions: [] },
      tool: { name: "armgs", version: "1" },
    };
    await write("cal.json", JSON.stringify(calibration));
    await write(
      "camera.csv",
      "width,height,fx,fy,cx,cy,mm_per_unit,color_us,depth_us\n20,10,100,100,5,5,0.5,1,1\n",
    );
    await write(
      "pose.csv",
      "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us\n0.3,0,0.5,3.141592653589793,0,0,1,1\n",
    );
    await write(
      "color.ppm",
      Buffer.concat([Buffer.from("P6\n20 10\n255\n"), Buffer.alloc(600)]),
    );
    const depth = Buffer.alloc(400);
    for (let i = 0; i < 200; i++)
      depth.writeUInt16BE(i % 20 === 0 ? 0 : i % 20 < 10 ? 800 : 1000, i * 2);
    await write(
      "depth.pgm",
      Buffer.concat([Buffer.from("P5\n20 10\n65535\n"), depth]),
    );
    await write("test.urdf", '<robot name="test"><link name="base"/></robot>');
    const cal = join(dir, "cal.json"),
      file = join(dir, "view.mcap");
    const child = spawn(
      process.execPath,
      [
        "bridge.mjs",
        "--port",
        "0",
        "--view",
        dir,
        "--calibration",
        cal,
        "--record",
        file,
        "--urdf",
        join(dir, "test.urdf"),
      ],
      { stdio: ["ignore", "pipe", "inherit"] },
    );
    t.after(() => child.kill("SIGKILL"));
    const [line] = await once(child.stdout, "data");
    const url = String(line).trim().split(" ").at(-1);
    const ws = new WebSocket(
      url,
      protocol.FoxgloveClient.SUPPORTED_SUBPROTOCOL,
    );
    t.after(() => ws.terminate());
    const client = new protocol.FoxgloveClient({ ws });
    const live = await new Promise((resolve, reject) => {
      const ids = new Map(),
        frames = new Frames();
      client.on("error", reject);
      client.on("advertise", (channels) => {
        for (const c of channels) ids.set(client.subscribe(c.id), c.topic);
      });
      client.on("message", (msg) => {
        const frame = frames.push(
          ids.get(msg.subscriptionId),
          JSON.parse(new TextDecoder().decode(msg.data)),
        );
        if (frame) resolve(frame);
      });
    });
    const exited = once(child, "exit");
    child.kill("SIGINT");
    assert.equal((await exited)[0], 0);
    const reader = new McapStreamReader(),
      channels = new Map(),
      frames = new Frames();
    reader.append(await readFile(file));
    const inputs = new Map();
    let recorded, robot;
    for (let r; (r = reader.nextRecord());) {
      if (r.type === "Channel") channels.set(r.id, r.topic);
      if (r.type === "Message") {
        const topic = channels.get(r.channelId),
          msg = JSON.parse(new TextDecoder().decode(r.data));
        if (topic === "/robot_description") robot = msg.data;
        inputs.set(topic, msg);
        recorded = frames.push(topic, msg) ?? recorded;
      }
    }
    assert.match(robot, /robot name="test"/);
    const cloud = inputs.get("/armgs/points");
    assert.ok(cloud, "点云应随 RGB-D 一起记录");
    assert.equal(cloud.frame_id, "base");
    assert.equal(cloud.point_stride, 16);
    assert.deepEqual(cloud.pose.position, { x: 0, y: 0, z: 0 });
    assert.deepEqual(
      cloud.fields.map((field) => field.name),
      ["x", "y", "z", "red", "green", "blue", "alpha"],
    );
    const packed = Buffer.from(cloud.data, "base64");
    assert.equal(packed.length, 45 * 16);
    const zs = new Set();
    for (let i = 0; i < packed.length; i += 16) {
      assert.ok(Number.isFinite(packed.readFloatLE(i)));
      assert.equal(packed[i + 15], 255);
      zs.add(packed.readFloatLE(i + 8).toFixed(6));
    }
    // 深度 800/1000、mm_per_unit=0.5、pose 抬高 0.5 米并绕 X 翻转。
    assert.deepEqual([...zs].sort(), ["0.000000", "0.100000"]);
    assert.deepEqual(live.raw, recorded.raw);
    assert.deepEqual(await live.png.arrayBuffer(), await recorded.png.arrayBuffer());
    assert.throws(() => point(live, [0, 5]), /缺失/);
    assert.throws(() => point(live, [9, 5]), /不稳定/);
    assert.throws(
      () =>
        target(live, [
          [15, 5],
          [5, 5],
        ]),
      /低于/,
    );
    assert.ok(Math.abs(target(live, [[5, 5]]).center_m[2] - 0.1) < 1e-6);
    const goal = target(recorded, [
      [5, 5],
      [15, 5],
    ]);
    for (const [i, expected] of [0.31, 0, 0.05].entries())
      assert.ok(Math.abs(goal.center_m[i] - expected) < 1e-6);
    const mixed = new Frames();
    for (const name of ["color", "depth", "intrinsics", "pick"]) {
      assert.equal(
        mixed.push("/armgs/" + name, {
          ...inputs.get("/armgs/" + name),
          timestamp: { sec: name === "depth" ? 1 : 2, nsec: 0 },
        }),
        undefined,
      );
    }
    await write("target.json", JSON.stringify(goal));
    const cmd = [
      "--calibration",
      cal,
      "--target",
      join(dir, "target.json"),
      "--radius",
      ".2",
      "--start",
      "-30",
      "--sweep",
      "60",
      "--elevation",
      "20",
      "--count",
      "7",
    ];
    const preview = () => promisify(execFile)("../bazel-bin/gs_orbit", cmd);
    const { stdout } = await preview();
    assert.equal(
      stdout.split("\n").filter((l) => l.startsWith("1,")).length,
      7,
    );
    calibration.matrix[0][3] = 0.02;
    await write("cal.json", JSON.stringify(calibration));
    await assert.rejects(preview, /mismatch/);
  },
);

test("binary camera feed decodes a split CBOR sample and finalizes MCAP", async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "armgs-stream-"));
  t.after(() => rm(dir, { recursive: true, force: true }));
  const width = 320,
    height = 240;
  const source = join(dir, "camera"),
    cal = join(dir, "cal.json"),
    record = join(dir, "live.mcap");
  const sample = new Encoder({ useRecords: false, mapsAsObjects: true }).encode(
    {
      camera: {
        width,
        height,
        fx: 300,
        fy: 300,
        cx: 160,
        cy: 120,
        // 设备用 uint64 上报微秒时间戳，cbor-x 会解码成 BigInt。
        color_us: 25786984021n,
        depth_us: 25786984021n,
        mm_per_unit: 1,
      },
      pose: {
        x_m: 0,
        y_m: 0,
        z_m: 0,
        rx_rad: 0,
        ry_rad: 0,
        rz_rad: 0,
        host_us: 60323n,
      },
      rgb: Buffer.alloc(width * height * 3, 24),
      depth: Buffer.alloc(width * height * 2, 1),
    },
  );
  await writeFile(join(dir, "sample"), sample);
  await writeFile(source, '#!/bin/sh\ncat "$(dirname "$0")/sample"\n');
  await chmod(source, 0o755);
  await writeFile(
    cal,
    JSON.stringify({
      schema: "armgs.handeye/1",
      mount: "wrist",
      parent_frame: "ee",
      child_frame: "camera",
      units: "m",
      row_major: true,
      matrix: [
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1],
      ],
    }),
  );
  await promisify(execFile)(process.execPath, [
    "bridge.mjs",
    "--capture",
    source,
    "--calibration",
    cal,
    "--record",
    record,
    "--once",
  ]);
  const reader = new McapStreamReader();
  reader.append(await readFile(record));
  let count = 0;
  for (let r; (r = reader.nextRecord());) if (r.type === "Message") count++;
  assert.equal(count, 6);
});

test("bridge listens on the host given by --host", { timeout: 15000 }, async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "armgs-host-"));
  t.after(() => rm(dir, { recursive: true, force: true }));
  const write = (name, data) => writeFile(join(dir, name), data);
  const cal = join(dir, "cal.json");
  await write(
    "cal.json",
    JSON.stringify({
      schema: "armgs.handeye/1",
      mount: "wrist",
      parent_frame: "ee",
      child_frame: "camera",
      units: "m",
      row_major: true,
      matrix: [
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1],
      ],
    }),
  );
  await write(
    "camera.csv",
    "width,height,fx,fy,cx,cy,mm_per_unit,color_us,depth_us\n20,10,100,100,5,5,0.5,1,1\n",
  );
  await write(
    "pose.csv",
    "x_m,y_m,z_m,rx_rad,ry_rad,rz_rad,can_us,host_us\n0,0,0,0,0,0,1,1\n",
  );
  await write(
    "color.ppm",
    Buffer.concat([Buffer.from("P6\n20 10\n255\n"), Buffer.alloc(600)]),
  );
  const depth = Buffer.alloc(400);
  for (let i = 0; i < 200; i++)
    depth.writeUInt16BE(i % 20 === 0 ? 0 : i % 20 < 10 ? 800 : 1000, i * 2);
  await write(
    "depth.pgm",
    Buffer.concat([Buffer.from("P5\n20 10\n65535\n"), depth]),
  );
  const child = spawn(
    process.execPath,
    [
      "bridge.mjs",
      "--host",
      "0.0.0.0",
      "--port",
      "0",
      "--view",
      dir,
      "--calibration",
      cal,
    ],
    { stdio: ["ignore", "pipe", "inherit"] },
  );
  t.after(() => child.kill("SIGKILL"));
  const [line] = await once(child.stdout, "data");
  const url = String(line).trim().split(" ").at(-1);
  assert.match(url, /^ws:\/\/0\.0\.0\.0:\d+$/);
  const ws = new WebSocket(
    url.replace("0.0.0.0", "127.0.0.1"),
    protocol.FoxgloveClient.SUPPORTED_SUBPROTOCOL,
  );
  t.after(() => ws.terminate());
  const client = new protocol.FoxgloveClient({ ws });
  const topics = new Promise((resolve, reject) => {
    client.on("error", reject);
    client.on("advertise", (channels) => resolve(channels.map((c) => c.topic)));
  });
  assert.equal((await topics).includes("/armgs/color"), true);
});
