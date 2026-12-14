import assert from "node:assert/strict";
import test from "node:test";

import {
  publishPendingTarget,
  requestPanel,
  subscribePanelRequests,
  takePendingTarget,
} from "../src/app/targetBridge.ts";

function storageStub() {
  const map = new Map();
  return {
    getItem: (key) => (map.has(key) ? map.get(key) : null),
    setItem: (key, value) => map.set(key, String(value)),
    removeItem: (key) => map.delete(key),
    clear: () => map.clear(),
  };
}

test("点选目标交接：发布后可取走一次，非法坐标与过期目标被忽略", () => {
  const previous = globalThis.sessionStorage;
  globalThis.sessionStorage = storageStub();
  try {
    publishPendingTarget({ center_m: [0.31, -0.02, 0.14], mode: "top_table" });
    assert.deepEqual(takePendingTarget(), {
      center_m: [0.31, -0.02, 0.14],
      mode: "top_table",
    });
    // 取走即清理，避免刷新页面或再次切面板时重复自动规划。
    assert.equal(takePendingTarget(), undefined);

    publishPendingTarget({ center_m: [Number.NaN, 0, 0.1] });
    assert.equal(takePendingTarget(), undefined);
  } finally {
    globalThis.sessionStorage = previous;
  }
});

test("点选目标交接：存储不可用时退回内存副本", () => {
  const previous = globalThis.sessionStorage;
  Object.defineProperty(globalThis, "sessionStorage", {
    value: undefined,
    configurable: true,
    writable: true,
  });
  try {
    publishPendingTarget({ center_m: [0.3, 0, 0.1], mode: "surface" });
    assert.deepEqual(takePendingTarget()?.center_m, [0.3, 0, 0.1]);
    assert.equal(takePendingTarget(), undefined);
  } finally {
    Object.defineProperty(globalThis, "sessionStorage", {
      value: previous,
      configurable: true,
      writable: true,
    });
  }
});

test("面板切换事件只触发当前监听者，取消订阅后不再收到", () => {
  const target = new EventTarget();
  const previous = {
    addEventListener: globalThis.addEventListener,
    removeEventListener: globalThis.removeEventListener,
    dispatchEvent: globalThis.dispatchEvent,
  };
  globalThis.addEventListener = target.addEventListener.bind(target);
  globalThis.removeEventListener = target.removeEventListener.bind(target);
  globalThis.dispatchEvent = target.dispatchEvent.bind(target);
  try {
    const seen = [];
    const unsubscribe = subscribePanelRequests((panel) => seen.push(panel));
    requestPanel("sim");
    requestPanel("armgs");
    unsubscribe();
    requestPanel("sim");
    assert.deepEqual(seen, ["sim", "armgs"]);
  } finally {
    Object.assign(globalThis, previous);
  }
});
