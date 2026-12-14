import { isEqual } from "lodash-es";
import type { SaveConfig } from "@lichtblick/suite-base/types/panels";

/** 面板布局与配置的本地持久化。保持简单：只存本地上位机自身需要的东西。 */

export type PanelId = "armgs" | "threeD" | "image" | "sim";

export type PanelState = {
  id: PanelId;
  title: string;
  config: Record<string, unknown>;
};

export type AppState = {
  version: number;
  panels: PanelState[];
  activePanel: PanelId;
};

const STORAGE_KEY = "armgs.viewer.state";
// 每次调整面板默认配置时递增，旧版本保存的布局会按新默认迁移一次。
const STATE_VERSION = 3;

/**
 * 3D 面板默认显示桥接反投影出的点云。彩色图仍可在面板设置里重新打开，
 * 但默认关闭，避免相机图像平面挡住点云；planarProjectionFactor=1 让
 * 重新打开时显示为平面，而不是 Lichtblick 默认的球面投影。
 */
const POINTS_TOPIC = "/armgs/points";
const PLAN_TOPIC = "/armgs/plan";
const URDF_TOPIC = "/robot_description";
const POINTS_CONFIG = { visible: true, colorMode: "rgba-fields", pointSize: 2 };
const PLAN_CONFIG = { visible: true, colorMode: "rgba-fields", pointSize: 6 };
const COLOR_CONFIG = { visible: false, planarProjectionFactor: 1 };
const URDF_CONFIG = { visible: true, displayMode: "visual" };
/** Lichtblick 默认相机距离 20 米，桌面点云只有一两米，需要单独给一个取景。 */
function cameraState() {
  return {
    distance: 1.45,
    perspective: true,
    phi: 60,
    target: [0, 0, 0],
    targetOffset: [0.22, 0.0, 0.20],
    targetOrientation: [0, 0, 0, 1],
    thetaOffset: 45,
    fovy: 45,
    near: 0.05,
    far: 100,
  };
}

/** URDF 与腕部相机的坐标系常驻，隐藏坐标轴避免遮挡机械臂；如需要可在面板设置里重新打开。 */
function hiddenFrames() {
  const frames = ["base", "base_link", "link1", "link2", "link3", "link4", "link5", "link6",
    "flange_link", "gripper_base", "gripper_link", "gripper_link1", "gripper_link2", "camera"];
  return Object.fromEntries(frames.map((frame) => [`frame:${frame}`, { visible: false }]));
}

export function defaultState(): AppState {
  return {
    version: STATE_VERSION,
    panels: [
      {
        id: "threeD",
        title: "3D",
        config: {
          // 跟随基座坐标系，直接显示桥接发布的点云与 TF。
          followMode: "follow-pose",
          followTf: "base",
          cameraState: cameraState(),
          topics: {
            [POINTS_TOPIC]: { ...POINTS_CONFIG },
            [PLAN_TOPIC]: { ...PLAN_CONFIG },
            [URDF_TOPIC]: { ...URDF_CONFIG },
            "/armgs/color": { ...COLOR_CONFIG },
          },
          // 关掉 TF 标签并缩小坐标轴，避免近距离观察点云时文字和箭头挡住画面。
          // 深色背景能让白墙、桌面等浅色点云从背景里分出来。
          scene: {
            backgroundColor: "#0d141b",
            mainLightMode: "headlight",
            directionalLightIntensity: 3.6,
            hemisphereLightIntensity: 2.0,
            transforms: { showLabel: false, axisScale: 0.4 },
          },
          transforms: hiddenFrames(),
        },
      },
      {
        id: "image",
        title: "图像",
        config: {
          imageMode: {
            imageTopic: "/armgs/color",
            calibrationTopic: "/armgs/intrinsics",
          },
        },
      },
      { id: "armgs", title: "扫描目标", config: {} },
      { id: "sim", title: "仿真", config: {} },
    ],
    activePanel: "sim",
  };
}

/**
 * 旧版本只把彩色图挂进 3D 面板，没有点云；相机也是 Lichtblick 默认的 20 米取景。
 * 升级后首次加载时补上点云、桌面取景和更小的 TF 坐标轴，之后版本号一致就不再覆盖。
 */
function migratePanel(panel: PanelState): PanelState {
  if (panel.id !== "threeD") {
    return panel;
  }
  const topics =
    typeof panel.config.topics === "object" &&
    panel.config.topics != undefined &&
    !Array.isArray(panel.config.topics)
      ? (panel.config.topics as Record<string, Record<string, unknown>>)
      : {};
  const scene =
    typeof panel.config.scene === "object" && panel.config.scene != undefined
      ? (panel.config.scene as Record<string, unknown>)
      : {};
  return {
    ...panel,
    config: {
      ...panel.config,
      cameraState: cameraState(),
      scene: {
        ...scene,
        backgroundColor: "#0d141b",
        mainLightMode: scene.mainLightMode ?? "headlight",
        directionalLightIntensity: scene.directionalLightIntensity ?? 3.6,
        hemisphereLightIntensity: scene.hemisphereLightIntensity ?? 2.0,
        transforms: { showLabel: false, axisScale: 0.4 },
      },
      transforms: hiddenFrames(),
      topics: {
        ...topics,
        [POINTS_TOPIC]: { ...topics[POINTS_TOPIC], ...POINTS_CONFIG },
        [PLAN_TOPIC]: { ...topics[PLAN_TOPIC], ...PLAN_CONFIG },
        [URDF_TOPIC]: { ...topics[URDF_TOPIC], ...URDF_CONFIG },
        "/armgs/color": { ...topics["/armgs/color"], ...COLOR_CONFIG },
      },
    },
  };
}

export function loadState(): AppState {
  try {
    const raw = globalThis.localStorage?.getItem(STORAGE_KEY);
    if (!raw) {
      return defaultState();
    }
    const parsed = JSON.parse(raw) as Partial<AppState>;
    if (!Array.isArray(parsed.panels) || parsed.panels.length === 0) {
      return defaultState();
    }
    const legacy = parsed.version !== STATE_VERSION;
    const panels = parsed.panels.map((panel) => {
      const normalized: PanelState = {
        id: panel.id,
        title: panel.title ?? panel.id,
        config: panel.config ?? {},
      };
      return legacy ? migratePanel(normalized) : normalized;
    });
    // 旧布局补上 MuJoCo 仿真面板；默认激活仿真，方便直接查看机械臂。
    if (legacy && !panels.some((panel) => panel.id === "sim")) {
      panels.push({ id: "sim", title: "仿真", config: {} });
    }
    const activePanel = panels.some((panel) => panel.id === parsed.activePanel)
      ? (parsed.activePanel as PanelId)
      : panels[0]!.id;
    return {
      version: STATE_VERSION,
      panels,
      activePanel,
    };
  } catch {
    return defaultState();
  }
}

export function saveState(state: AppState): void {
  try {
    const raw = JSON.stringify(state);
    if (raw != undefined) {
      globalThis.localStorage?.setItem(STORAGE_KEY, raw);
    }
  } catch {
    // 存储不可用时忽略，不影响使用。
  }
}

/** Apply partial or functional changes to the latest state, ignoring identical saves. */
export function updatePanelConfig(
  state: AppState,
  id: PanelId,
  update: Parameters<SaveConfig<PanelState["config"]>>[0],
): AppState {
  const panel = state.panels.find((item) => item.id === id);
  if (!panel) return state;
  const patch = typeof update === "function" ? update(panel.config) : update;
  const config = { ...panel.config, ...patch };
  if (isEqual(panel.config, config)) return state;
  return {
    ...state,
    panels: state.panels.map((item) => (item === panel ? { ...item, config } : item)),
  };
}
