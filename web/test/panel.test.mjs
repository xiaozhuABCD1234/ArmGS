import test from "node:test";
import assert from "node:assert/strict";
import { JSDOM } from "jsdom";
import { act } from "react";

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
