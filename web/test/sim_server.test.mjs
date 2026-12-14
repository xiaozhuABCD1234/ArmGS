import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { once } from "node:events";
import { existsSync } from "node:fs";
import { readFile } from "node:fs/promises";
import { createServer } from "node:net";
import { fileURLToPath } from "node:url";
import test from "node:test";
import protocol from "@foxglove/ws-protocol";
import WebSocket from "ws";

import { Frames, point, target } from "../src/panels/armgs/pick.ts";

const SIM_BINARY = fileURLToPath(new URL("../../bazel-bin/sim/armgs_sim", import.meta.url));
const MODEL = fileURLToPath(new URL("../../sim/model/scene.xml", import.meta.url));
const CALIBRATION = fileURLToPath(new URL("../../sim/config/handeye.json", import.meta.url));
const SCENE = fileURLToPath(new URL("../../sim/config/scene.json", import.meta.url));
const WEB_DIST = fileURLToPath(new URL("dist", import.meta.url));

async function freePort() {
  return await new Promise((resolve, reject) => {
    const server = createServer();
    server.once("error", reject);
    server.listen(0, "127.0.0.1", () => {
      const address = server.address();
      const port = typeof address === "object" && address != null ? address.port : 0;
      server.close(() => resolve(port));
    });
  });
}

const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

test(
  "仿真服务：广告 depth/pick/joint_states，RGB-D 可点选且关节角持续广播",
  { timeout: 45000 },
  async (t) => {
    if (!existsSync(SIM_BINARY)) {
      t.skip("armgs_sim 尚未构建，跳过仿真服务集成测试");
      return;
    }
    const port = await freePort();
    const child = spawn(
      SIM_BINARY,
      [
        "--serve",
        "--port",
        String(port),
        "--web-dir",
        WEB_DIST,
        "--model",
        MODEL,
        "--handeye",
        CALIBRATION,
        "--scene",
        SCENE,
      ],
      { stdio: ["ignore", "pipe", "pipe"] },
    );
    let stderr = "";
    child.stderr.on("data", (chunk) => {
      stderr += chunk.toString().slice(0, 4000);
    });
    t.after(async () => {
      if (child.exitCode == null) {
        child.kill("SIGINT");
        await Promise.race([once(child, "exit"), delay(3000)]);
        if (child.exitCode == null) {
          child.kill("SIGKILL");
        }
      }
    });

    const base = `http://127.0.0.1:${port}`;
    let healthy = false;
    for (let attempt = 0; attempt < 80; attempt++) {
      try {
        const response = await fetch(base + "/api/health");
        if (response.ok) {
          healthy = true;
          break;
        }
      } catch {
        // 服务尚未监听，继续等待。
      }
      if (child.exitCode != null) {
        break;
      }
      await delay(100);
    }
    assert.ok(healthy, "仿真服务未就绪: " + stderr);

    const calibration = JSON.parse(await readFile(CALIBRATION, "utf8"));
    const ws = new WebSocket(
      `ws://127.0.0.1:${port}`,
      protocol.FoxgloveClient.SUPPORTED_SUBPROTOCOL,
    );
    t.after(() => ws.terminate());
    const client = new protocol.FoxgloveClient({ ws });
    const ids = new Map();
    const frames = new Frames();
    const joints = [];
    let robot = "";
    let picked;
    let advertiseTopics = [];

    await new Promise((resolve, reject) => {
      const timer = setTimeout(
        () =>
          reject(
            new Error(
              `等待 RGB-D/关节数据超时: topics=${advertiseTopics.join(",")} joints=${joints.length}`,
            ),
          ),
        20000,
      );
      client.on("error", reject);
      client.on("advertise", (channels) => {
        advertiseTopics = channels.map((channel) => channel.topic);
        for (const channel of channels) {
          const wanted = [
            "/robot_description",
            "/joint_states",
            "/armgs/color",
            "/armgs/depth",
            "/armgs/intrinsics",
            "/armgs/pick",
          ];
          if (wanted.includes(channel.topic)) {
            ids.set(client.subscribe(channel.id), channel.topic);
          }
        }
      });
      client.on("message", (message) => {
        const topic = ids.get(message.subscriptionId);
        const data = JSON.parse(new TextDecoder().decode(message.data));
        if (topic === "/robot_description") {
          robot = data.data;
        } else if (topic === "/joint_states") {
          joints.push(data);
        } else if (topic?.startsWith("/armgs/")) {
          const frame = frames.push(topic, data);
          if (frame) {
            picked = frame;
          }
        }
        if (picked != undefined && joints.length >= 2 && robot !== "") {
          clearTimeout(timer);
          resolve();
        }
      });
    });

    assert.ok(advertiseTopics.includes("/armgs/depth"));
    assert.ok(advertiseTopics.includes("/armgs/pick"));
    assert.ok(advertiseTopics.includes("/joint_states"));
    assert.match(robot, /robot name="piper"/);

    // 中心像素应落在目标上；wrist_matrix 必须与 handeye.json 的行主序一致。
    const center = point(picked, [424, 265]);
    assert.ok(center.every(Number.isFinite));
    assert.ok(center[2] > 0.05 && center[2] < 0.5, "中心点应落在桌面目标附近: " + center);
    const goal = target(picked, [[424, 265]]);
    assert.equal(goal.schema, "armgs.target/1");
    assert.equal(goal.mode, "surface");
    goal.wrist_matrix.forEach((row, rowIndex) => {
      row.forEach((value, columnIndex) => {
        assert.ok(
          Math.abs(value - calibration.matrix[rowIndex][columnIndex]) < 1e-9,
          `wrist_matrix[${rowIndex}][${columnIndex}] 与标定不一致`,
        );
      });
    });

    assert.deepEqual(joints[0].name, [
      "joint1",
      "joint2",
      "joint3",
      "joint4",
      "joint5",
      "joint6",
    ]);
    assert.equal(joints[0].position.length, 6);
    assert.ok(joints[0].position.every(Number.isFinite));
  },
);
