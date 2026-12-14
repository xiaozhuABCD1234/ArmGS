/**
 * 「扫描目标」与「轨迹测试」两个侧栏面板之间的轻量交接。
 *
 * 两个面板不会同时挂载：点选面板把目标写入 sessionStorage 并请求切到轨迹测试，
 * 轨迹测试挂载后取走目标、自动带入中心并规划。使用事件而不是把回调层层透传，
 * 是为了保持 ArmgsPanel 仍然是一个只依赖 PanelExtensionContext 的纯面板。
 */

export type SidePanelId = "armgs" | "sim";

export type PendingTarget = {
  center_m: [number, number, number];
  mode?: string;
};

const TARGET_KEY = "armgs.pendingTarget";
const TARGET_TTL_MS = 60_000;
const PANEL_EVENT_PREFIX = "armgs:panel:";

// sessionStorage 不可用时（隐私模式、测试环境）退化为同一页面内的内存交接。
let memoryTarget: { target: PendingTarget; storedAt: number } | undefined;

function storage(): Storage | undefined {
  try {
    return globalThis.sessionStorage;
  } catch {
    return undefined;
  }
}

export function publishPendingTarget(target: PendingTarget): void {
  const entry = { target, storedAt: Date.now() };
  memoryTarget = entry;
  try {
    const raw = JSON.stringify(entry);
    if (raw != undefined) {
      storage()?.setItem(TARGET_KEY, raw);
    }
  } catch {
    // 存储不可用时内存副本仍能在本次页面会话内交接。
  }
}

/** 取走最近发布且未过期的点选目标；调用后清除，避免刷新页面时重复自动规划。 */
export function takePendingTarget(): PendingTarget | undefined {
  let raw: string | null | undefined;
  try {
    raw = storage()?.getItem(TARGET_KEY);
    storage()?.removeItem(TARGET_KEY);
  } catch {
    raw = undefined;
  }
  let entry: { target?: PendingTarget; storedAt?: number } | undefined;
  if (raw != null && raw !== "") {
    try {
      entry = JSON.parse(raw) as { target?: PendingTarget; storedAt?: number };
    } catch {
      entry = undefined;
    }
  }
  if (entry == undefined) {
    entry = memoryTarget;
  }
  memoryTarget = undefined;
  if (entry?.target == undefined) {
    return undefined;
  }
  if (entry.storedAt != undefined && Date.now() - entry.storedAt > TARGET_TTL_MS) {
    return undefined;
  }
  const center = entry.target.center_m;
  if (
    !Array.isArray(center) ||
    center.length !== 3 ||
    !center.every((value) => typeof value === "number" && Number.isFinite(value))
  ) {
    return undefined;
  }
  return entry.target;
}

/** 请求 Workspace 切换到某个侧栏面板。 */
export function requestPanel(panel: SidePanelId): void {
  if (typeof globalThis.dispatchEvent !== "function" || typeof Event !== "function") {
    return;
  }
  globalThis.dispatchEvent(new Event(PANEL_EVENT_PREFIX + panel));
}

/** 监听侧栏切换请求，返回取消订阅函数。 */
export function subscribePanelRequests(handler: (panel: SidePanelId) => void): () => void {
  if (typeof globalThis.addEventListener !== "function") {
    return () => undefined;
  }
  const listeners: Array<[string, () => void]> = (["armgs", "sim"] as const).map((panel) => {
    const listener = (): void => handler(panel);
    globalThis.addEventListener(PANEL_EVENT_PREFIX + panel, listener);
    return [PANEL_EVENT_PREFIX + panel, listener];
  });
  return () => {
    for (const [name, listener] of listeners) {
      globalThis.removeEventListener(name, listener);
    }
  };
}
