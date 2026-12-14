import { createRequire } from "node:module";
import assert from "node:assert/strict";
import test from "node:test";
import { JSDOM } from "jsdom";
import React, { act } from "react";
import { createRoot } from "react-dom/client";
import { defaultState, loadState, updatePanelConfig } from "../src/app/state.ts";

test("重复保存不触发状态更新，增量更新保留其他面板和原有设置", () => {
  const original = defaultState();
  const same = structuredClone(original.panels[0].config);
  assert.equal(updatePanelConfig(original, "threeD", same), original);
  const first = updatePanelConfig(original, "threeD", { scale: 1 });
  const second = updatePanelConfig(first, "threeD", (config) => ({ scale: config.scale + 1 }));
  assert.equal(second.panels[0].config.scale, 2);
  assert.equal(second.panels[0].config.followTf, "base");
  assert.equal(second.panels[1], original.panels[1]);
  assert.equal(original.panels[0].config.scale, undefined);
});

test("面板配置变化不重新初始化依赖 saveConfig 的渲染器", async () => {
  const dom = new JSDOM("<div id='root'></div>");
  Object.assign(globalThis, {
    React, window: dom.window, document: dom.window.document, IS_REACT_ACT_ENVIRONMENT: true,
  });
  const { default: PanelHost } = createRequire(import.meta.url)("../src/app/PanelHost.tsx");
  let starts = 0;
  let stops = 0;
  let save;
  function Adapter({ saveConfig }) {
    React.useLayoutEffect(() => {
      starts++;
      save = saveConfig;
      return () => { stops++; };
    }, [saveConfig]);
    return null;
  }
  const root = createRoot(document.getElementById("root"));
  const calls = [];
  const props = {
    panelId: "threeD", panelType: "3D", title: "3D", adapter: Adapter,
    onConfigChange: (...args) => calls.push(args),
  };
  for (let i = 0; i < 10; i++) {
    await act(async () => root.render(React.createElement(PanelHost, { ...props, config: { i } })));
  }
  save({ scale: 2 });
  assert.deepEqual(calls, [["threeD", { scale: 2 }]]);
  assert.equal(starts, 1);
  assert.equal(stops, 0);
  await act(async () => root.unmount());
  assert.equal(stops, 1);
  dom.window.close();
});

test("旧版 3D 配置自动补上点云并关闭相机图像平面", () => {
  const saved = {
    panels: [
      {
        id: "threeD",
        title: "3D",
        config: {
          followMode: "follow-pose",
          followTf: "base",
          topics: { "/armgs/color": { visible: true } },
        },
      },
      { id: "armgs", title: "扫描目标", config: {} },
    ],
    activePanel: "armgs",
  };
  const previous = globalThis.localStorage;
  globalThis.localStorage = { getItem: () => JSON.stringify(saved) };
  try {
    const migrated = loadState();
    assert.equal(migrated.version, 4);
    const config = migrated.panels[0].config;
    assert.equal(config.followTf, "base");
    assert.equal(config.topics["/armgs/points"].visible, true);
    assert.equal(config.topics["/armgs/points"].colorMode, "rgba-fields");
    assert.equal(config.topics["/armgs/plan"].visible, true);
    assert.equal(config.topics["/robot_description"].visible, true);
    assert.equal(config.topics["/robot_description"].displayMode, "visual");
    // URDF 关节点必须显式可见，否则 3D 机械臂不会随 joint_states 运动。
    assert.equal(config.topics["/joint_states"].visible, true);
    assert.equal(config.topics["/armgs/color"].visible, false);
    assert.equal(config.topics["/armgs/color"].planarProjectionFactor, 1);
    assert.equal(config.cameraState.distance, 1.45);
    assert.equal(config.cameraState.near, 0.05);
    assert.equal(config.scene.backgroundColor, "#0d141b");
    assert.equal(config.scene.transforms.showLabel, false);
    assert.equal(config.scene.transforms.axisScale, 0.4);
    // 旧布局补上仿真面板，且原扫描目标面板保留。
    assert.equal(migrated.panels.some((panel) => panel.id === "sim"), true);
    assert.equal(migrated.panels.some((panel) => panel.id === "armgs"), true);
    assert.equal(migrated.panels.find((panel) => panel.id === "sim").title, "轨迹测试");

    // 用户之后主动打开彩色平面时，不再被迁移覆盖。
    config.topics["/armgs/color"].visible = true;
    globalThis.localStorage = { getItem: () => JSON.stringify(migrated) };
    const reloaded = loadState();
    assert.equal(reloaded.panels[0].config.topics["/armgs/color"].visible, true);
  } finally {
    globalThis.localStorage = previous;
  }
});
