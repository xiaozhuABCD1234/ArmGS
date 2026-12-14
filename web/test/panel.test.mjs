import test from "node:test";
import assert from "node:assert/strict";
import { JSDOM } from "jsdom";
import React, { act } from "react";

test("点选面板按缩放换算像素、冻结画面并在拖动时间轴后重置", async (t) => {
  let decoded = 0;
  let closed = 0;
  let painted = 0;
  globalThis.createImageBitmap = async (blob) => {
    assert.equal(blob.type, "image/png");
    decoded++;
    return { width: 20, height: 10, close() { closed++; } };
  };
  t.after(() => { delete globalThis.createImageBitmap; });
  const dom = new JSDOM("<div id='host'></div>", { pretendToBeVisual: true });
  const { window } = dom;
  window.HTMLCanvasElement.prototype.getContext = () => ({
    drawImage() { painted++; },
  });
  Object.assign(globalThis, {
    window,
    document: window.document,
    HTMLFormElement: window.HTMLFormElement,
    HTMLElement: window.HTMLElement,
    Node: window.Node,
    getComputedStyle: window.getComputedStyle,
    IS_REACT_ACT_ENVIRONMENT: true,
  });
  const { initArmgsPanel } = await import("../src/panels/armgs/Panel.tsx");
  const host = document.getElementById("host");
  const ctx = { panelElement: host, watch() {}, subscribe() {}, onRender: undefined };
  let cleanup;
  await act(async () => {
    cleanup = initArmgsPanel(ctx);
  });
  const depth = Buffer.alloc(400);
  for (let i = 0; i < 200; i++)
    depth.writeUInt16LE(i % 20 < 10 ? 800 : 1000, i * 2);
  const messages = {
    depth: {
      width: 20,
      height: 10,
      step: 40,
      encoding: "16UC1",
      data: depth.toString("base64"),
    },
    color: { format: "png", data: "AA==" },
    intrinsics: { width: 20, height: 10, K: [100, 0, 5, 0, 100, 5, 0, 0, 1] },
    pick: {
      mm_per_unit: 0.5,
      wrist: [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
      base_camera: [1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0.31, 0, 0.5, 1],
    },
  };
  const publish = async (sec) =>
    act(async () =>
      ctx.onRender(
        {
          currentFrame: Object.entries(messages).map(([k, v]) => ({
            topic: "/armgs/" + k,
            message: { ...v, timestamp: { sec, nsec: 0 } },
          })),
        },
        () => {},
      ),
    );
  await publish(1);
  const img = host.querySelector("canvas");
  img.getBoundingClientRect = () => ({
    left: 10,
    top: 10,
    width: 200,
    height: 100,
  });
  const click = async (x) =>
    act(async () => {
      img.dispatchEvent(
        new window.MouseEvent("click", {
          bubbles: true,
          clientX: x,
          clientY: 65,
        }),
      );
    });
  for (let i = 2; i <= 50; i++) {
    await publish(i);
    assert.equal(host.querySelector("canvas"), img);
    assert.equal(closed, i);
  }
  assert.equal(painted, 50);
  await click(65);
  assert.match(host.textContent, /已冻结/);
  await publish(51);
  assert.equal(decoded, 50);
  assert.equal(host.querySelector("canvas"), img);
  await click(165);
  assert.match(host.textContent, /Z 0.0500/);
  assert.equal(host.querySelector("button:last-child").disabled, false);
  await act(async () => ctx.onRender({ didSeek: true }, () => {}));
  assert.equal(img.width, 0);
  assert.equal(decoded, closed);
  await publish(52);
  assert.equal(painted, 51);
  await act(async () => cleanup());
  assert.equal(decoded, closed);
  window.close();
});

test("解码积压只保留最新一帧，清空后释放迟到的位图", async (t) => {
  const { Preview } = await import("../src/panels/armgs/preview.ts");
  const work = [];
  const closed = [];
  const drawn = [];
  globalThis.createImageBitmap = (png) => new Promise((resolve) => {
    work.push(() => resolve({ png, width: 20, height: 10, close() { closed.push(png); } }));
  });
  t.after(() => { delete globalThis.createImageBitmap; });
  const preview = new Preview({
    getContext: () => ({ drawImage(bitmap) { drawn.push(bitmap.png); } }),
  }, (error) => assert.equal(error, ""));
  const send = (png) => preview.push({ png, intrinsics: { width: 20, height: 10 } });
  for (let i = 0; i < 100; i++) send(i);
  assert.equal(work.length, 1);
  work.shift()();
  await Promise.resolve();
  assert.equal(preview.displayed.png, 0);
  assert.equal(work.length, 1);
  preview.clear();
  work.shift()();
  await Promise.resolve();
  assert.deepEqual(closed, [0, 99]);
  assert.deepEqual(drawn, [0]);
  assert.equal(preview.displayed, undefined);
});

test("轨迹测试面板采纳后端自动调整的规划参数并沿用生效轨迹", async () => {
  const dom = new JSDOM("<div id='host'></div>", { url: "http://127.0.0.1:8765/" });
  const { window } = dom;
  const originalFetch = globalThis.fetch;
  const overrides = {
    window,
    document: window.document,
    HTMLFormElement: window.HTMLFormElement,
    HTMLElement: window.HTMLElement,
    Node: window.Node,
    getComputedStyle: window.getComputedStyle,
    IS_REACT_ACT_ENVIRONMENT: true,
  };
  const previous = {};
  for (const key of Object.keys(overrides)) {
    previous[key] = globalThis[key];
  }
  Object.assign(globalThis, overrides);
  const { createRoot } = await import("react-dom/client");

  const baseParams = {
    center_m: [0.32, 0, 0.1],
    radius_m: 0.16,
    count: 8,
    start_deg: 158,
    sweep_deg: 44,
    elevations_deg: [50, 60, 70],
    roll_deg: 0,
  };
  const targetCenter = [0.3, 0.1, 0.25];
  const effective = {
    ...baseParams,
    center_m: targetCenter,
    radius_m: 0.12,
    elevations_deg: [45, 57],
  };
  let currentParams = baseParams;
  const commands = [];
  const jsonResponse = (body) =>
    new Response(JSON.stringify(body), {
      status: 200,
      headers: { "Content-Type": "application/json" },
    });
  const stateResponse = () => ({
    server_time_ms: Date.now(),
    sim: {
      mode: "idle",
      stage: "",
      message: "",
      error: "",
      progress: { waypoint: 0, waypoints: 8, capture: 0, captures: 8 },
      sim_time_s: 0,
    },
    robot: {
      model: "piper",
      joint_names: ["j1", "j2", "j3", "j4", "j5", "j6"],
      joints_rad: [0, 0, 0, 0, 0, 0],
    },
    camera: { width: 20, height: 10, url: "/api/camera.jpg" },
    plan: {
      valid: true,
      params: currentParams,
      views: [],
      waypoint_count: 8,
      capture_count: 8,
      reachable: true,
      error: "",
    },
    capture: {
      active: false,
      paused: false,
      done: false,
      dataset_dir: "",
      captured: 0,
      total: 8,
      views: [],
    },
  });

  globalThis.fetch = async (url, init = {}) => {
    const path = String(url).split("?")[0];
    if (path.endsWith("/api/state")) {
      return jsonResponse(stateResponse());
    }
    if (path.endsWith("/api/command")) {
      const command = JSON.parse(init.body);
      commands.push(command);
      if (command.cmd === "plan") {
        // 真实后端在请求参数不可达时会自动回退，并在 state.plan.params 返回生效值。
        currentParams = effective;
        return jsonResponse({ ok: true, message: "半径/仰角不可达，已自动调整" });
      }
      if (command.cmd === "start") {
        return jsonResponse({ ok: true, message: "已开始自动采集" });
      }
      return jsonResponse({ ok: true, message: "ok" });
    }
    return new Response(new Blob([new Uint8Array([0xff, 0xd8, 0xff])], { type: "image/jpeg" }), {
      status: 200,
    });
  };

  let root;
  const host = window.document.getElementById("host");
  const saved = [];
  const input = (label) => host.querySelector(`input[aria-label="${label}"]`);
  const findButton = (text) =>
    [...host.querySelectorAll("button")].find((button) => button.textContent?.includes(text));
  const feedbackText = () => host.querySelector(".armgs-sim-alerts")?.textContent ?? "";
  const waitFor = async (predicate, description) => {
    const deadline = Date.now() + 3000;
    while (!predicate()) {
      if (Date.now() > deadline) {
        throw new Error(
          `等待超时：${description}；commands=${JSON.stringify(commands)}；feedback=${feedbackText()}`,
        );
      }
      await act(async () => {
        await new Promise((resolve) => setTimeout(resolve, 10));
      });
    }
  };
  try {
    // 点选目标交接：挂载后自动带入中心并按当前参数规划，随后应采纳后端生效参数。
    const { publishPendingTarget } = await import("../src/app/targetBridge.ts");
    publishPendingTarget({ center_m: targetCenter, mode: "top" });
    const { SimPanel } = await import("../src/panels/sim/SimPanel.tsx");
    root = createRoot(host);
    await act(async () => {
      root.render(
        React.createElement(SimPanel, {
          config: {},
          saveConfig: (config) => {
            saved.push(config);
          },
        }),
      );
    });

    await waitFor(() => feedbackText().includes("已采用生效规划参数"), "规划完成并采纳生效参数");
    assert.deepEqual(commands.map((command) => command.cmd), ["plan"]);
    assert.deepEqual(commands[0].params.center_m, targetCenter);
    assert.equal(commands[0].params.radius_m, 0.16);
    assert.deepEqual(commands[0].params.elevations_deg, [50, 60, 70]);
    assert.match(feedbackText(), /半径\/仰角不可达，已自动调整/);
    assert.deepEqual(saved[0], { planParams: effective });
    // 表单、plannedRef 与配置都切换为服务端生效参数。
    assert.equal(input("半径（米）").value, "0.12");
    assert.equal(input("目标中心 X（米）").value, "0.3");
    assert.equal(input("目标中心 Z（米）").value, "0.25");
    assert.equal(input("第 1 层仰角（度）").value, "45");
    assert.equal(input("第 2 层仰角（度）").value, "57");
    assert.equal(input("第 3 层仰角（度）"), null);

    // 表单已与生效轨迹一致，「开始执行」直接开始，不会按旧参数重新规划。
    await act(async () => {
      findButton("开始执行").click();
    });
    await waitFor(() => commands.length >= 2, "直接开始执行");
    assert.deepEqual(commands.map((command) => command.cmd), ["plan", "start"]);
    assert.deepEqual(commands[1], { cmd: "start" });
    await waitFor(() => findButton("开始执行").disabled === false, "开始按钮恢复可用");

    // 规划采纳后用户仍可继续编辑参数：输入不应被轮询结果或 plannedRef 覆盖回生效值。
    const radiusInput = input("半径（米）");
    await act(async () => {
      const setter = Object.getOwnPropertyDescriptor(window.HTMLInputElement.prototype, "value").set;
      setter.call(radiusInput, "0.2");
      radiusInput.dispatchEvent(new window.Event("input", { bubbles: true }));
    });
    assert.equal(input("半径（米）").value, "0.2");
    // 修改参数后点「开始执行」：先按新参数规划，采纳后端生效参数后再自动开始，start 不携带参数。
    await act(async () => {
      findButton("开始执行").click();
    });
    await waitFor(() => commands.length >= 4, "自动规划并开始执行");
    assert.deepEqual(commands.slice(2).map((command) => command.cmd), ["plan", "start"]);
    assert.equal(commands[2].params.radius_m, 0.2);
    assert.deepEqual(commands[3], { cmd: "start" });
    assert.match(feedbackText(), /已开始自动采集（半径\/仰角不可达，已自动调整）/);
    await waitFor(() => input("半径（米）").value === "0.12", "表单恢复为生效参数");
    assert.deepEqual(saved[saved.length - 1], { planParams: effective });
  } finally {
    if (root != undefined) {
      await act(async () => {
        root.unmount();
      });
    }
    globalThis.fetch = originalFetch;
    for (const key of Object.keys(previous)) {
      if (previous[key] === undefined) {
        delete globalThis[key];
      } else {
        globalThis[key] = previous[key];
      }
    }
    dom.window.close();
  }
});
