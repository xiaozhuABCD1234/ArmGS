import { useCallback, useEffect, useMemo, useRef, useState } from "react";

import type { PanelExtensionContext } from "@lichtblick/suite";
import { createSyncRoot } from "@lichtblick/suite-base/panels/createSyncRoot";

import { publishPendingTarget, requestPanel } from "../../app/targetBridge";
import { deriveApiBase } from "../sim/api";
import { Frames, point, target, topics, type Frame, type Pixel } from "./pick";
import { Preview } from "./preview";

type Mode = "top" | "point";

/** ArmGS 扫描目标点选面板。逻辑与扩展版一致，改由内置面板宿主托管。 */
export function ArmgsPanel({ context }: { context: PanelExtensionContext }): React.JSX.Element {
  const frames = useMemo(() => new Frames(), []);
  const canvas = useRef<HTMLCanvasElement>(null);
  const preview = useRef<Preview>();
  const [ready, setReady] = useState(false);
  const [error, setError] = useState("");
  const [frozen, setFrozen] = useState<Frame>();
  const [mode, setMode] = useState<Mode>("top");
  const [pixels, setPixels] = useState<Pixel[]>([]);
  const [warning, setWarning] = useState("");
  const [handoff, setHandoff] = useState(false);

  const needed = mode === "top" ? 2 : 1;

  const reset = useCallback(() => {
    preview.current?.resume();
    setFrozen(undefined);
    setPixels([]);
    setWarning("");
  }, []);

  useEffect(() => {
    if (!canvas.current) return;
    const viewer = new Preview(canvas.current, (message) => {
      setError(message);
      setReady(viewer.displayed != undefined);
    });
    preview.current = viewer;
    context.onRender = (renderState, done) => {
      try {
        if (renderState.didSeek) {
          frames.pending.clear();
          viewer.clear();
          setReady(false);
          setError("");
          setFrozen(undefined);
          setPixels([]);
          setWarning("");
        }
        for (const event of renderState.currentFrame ?? []) {
          const next = frames.push(event.topic, event.message);
          if (next) viewer.push(next);
        }
      } catch (err) {
        setError((err as Error).message);
      } finally {
        done();
      }
    };
    context.watch("currentFrame");
    context.watch("didSeek");
    context.subscribe(topics);
    return () => {
      context.onRender = undefined;
      viewer.clear();
      preview.current = undefined;
      frames.pending.clear();
    };
  }, [context, frames]);

  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      if (event.key === "Escape") {
        reset();
      }
    };
    if (typeof globalThis.addEventListener !== "function") {
      return;
    }
    globalThis.addEventListener("keydown", onKey);
    return () => globalThis.removeEventListener("keydown", onKey);
  }, [reset]);

  const result = useMemo(
    () => (frozen && pixels.length === needed ? target(frozen, pixels) : undefined),
    [frozen, pixels, needed],
  );

  const click = useCallback(
    (event: React.MouseEvent<HTMLCanvasElement>) => {
      const current = preview.current?.displayed;
      if (!current) {
        return;
      }
      const box = event.currentTarget.getBoundingClientRect();
      const { width, height } = current.intrinsics;
      if (!box.width || !box.height) return;
      const pixel: Pixel = [
        Math.floor(((event.clientX - box.left) * width) / box.width),
        Math.floor(((event.clientY - box.top) * height) / box.height),
      ];
      try {
        point(current, pixel);
        const next = result ? [pixel] : [...pixels, pixel];
        if (next.length === needed) {
          target(current, next);
        }
        preview.current?.freeze();
        setFrozen(current);
        setPixels(next);
        setWarning("");
      } catch (err) {
        setWarning((err as Error).message);
      }
    },
    [needed, pixels, result],
  );

  const save = useCallback(() => {
    if (!result) {
      return;
    }
    const link = document.createElement("a");
    link.href = URL.createObjectURL(
      new Blob([JSON.stringify(result, null, 2) ?? "{}"], { type: "application/json" }),
    );
    link.download = "target.json";
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  }, [result]);

  // 点选结果直接交给轨迹测试面板：先确认控制 REST 在线，避免桥接后端未启动时
  // 误切到一个不可用的面板；坐标不经过 target.json 文件往返。
  const useForTrajectoryTest = useCallback(async () => {
    if (!result || handoff) {
      return;
    }
    const base = deriveApiBase();
    setHandoff(true);
    setWarning("");
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 1500);
    try {
      const response = await fetch(`${base}/api/health`, {
        cache: "no-store",
        signal: controller.signal,
      });
      if (!response.ok) {
        throw new Error(`HTTP ${response.status}`);
      }
      publishPendingTarget({
        center_m: [result.center_m[0], result.center_m[1], result.center_m[2]],
        mode: result.mode,
      });
      requestPanel("sim");
    } catch {
      setWarning(`未连接轨迹测试后端（${base}），无法带入目标`);
    } finally {
      clearTimeout(timer);
      setHandoff(false);
    }
  }, [result, handoff]);

  return (
    <main style={panelStyle}>
      <div style={{ padding: 14, display: "grid", gap: 12 }}>
        <header style={{ display: "flex", justifyContent: "space-between", alignItems: "center" }}>
          <strong>ArmGS 扫描目标</strong>
          <small style={{ color: "#75ddca" }}>
            {frozen ? "已冻结" : ready ? "跟随数据源" : "等待 RGB-D"}
          </small>
        </header>

        <div style={{ display: "flex", gap: 6 }}>
          {(
            [
              ["top", "顶面 + 桌面"],
              ["point", "表面点"],
            ] as const
          ).map(([id, label]) => (
            <button
              key={id}
              onClick={() => {
                reset();
                setMode(id);
              }}
              style={{
                flex: 1,
                padding: 8,
                border: 0,
                borderRadius: 6,
                cursor: "pointer",
                background: mode === id ? "#86e4d2" : "#243342",
                color: mode === id ? "#0d2726" : "#dbe7f2",
              }}
            >
              {label}
            </button>
          ))}
        </div>

        <div
          hidden={!ready}
          style={{ position: "relative", lineHeight: 0 }}
          onContextMenu={(event) => {
            event.preventDefault();
            reset();
          }}
        >
          <canvas
            ref={canvas}
            aria-label="相机彩色图"
            draggable={false}
            onClick={click}
            style={{ width: "100%", cursor: "crosshair" }}
          />
          {frozen && pixels.map(([x, y], index) => (
            <span
              key={index}
              style={{
                position: "absolute",
                left: `${(100 * (x + 0.5)) / frozen.intrinsics.width}%`,
                top: `${(100 * (y + 0.5)) / frozen.intrinsics.height}%`,
                transform: "translate(-50%,-50%)",
                width: 14,
                height: 14,
                borderRadius: 20,
                border: `3px solid ${index ? "#43edff" : "#ffc544"}`,
                boxShadow: "0 0 0 2px #111",
                pointerEvents: "none",
              }}
            />
          ))}
        </div>

        <div
          aria-live="polite"
          style={{ color: warning || error ? "#ffc477" : "#bfd0df", minHeight: 20 }}
        >
          {warning ||
            error ||
            (!ready
              ? "连接 Foxglove WebSocket 或打开 ArmGS MCAP"
              : result
                ? "基座坐标 · 米"
                : mode === "point"
                  ? "点击目标表面"
                  : pixels.length
                    ? "② 点击旁边的水平桌面"
                    : "① 点击物体顶面中心，自动冻结当前帧")}
        </div>

        {result && (
          <div style={{ font: "15px monospace" }}>
            {result.center_m.map((value, index) => `XYZ`[index] + " " + value.toFixed(4)).join("　")}
          </div>
        )}

        <div style={{ display: "flex", gap: 10 }}>
          <button onClick={reset} style={buttonStyle}>
            重新点选
          </button>
          <button
            onClick={save}
            disabled={!result || !!warning || !!error}
            style={{
              ...buttonStyle,
              flex: 1,
              border: 0,
              background: result ? "#86e4d2" : "#344656",
              color: result ? "#102620" : "#bfced9",
            }}
          >
            下载 target.json
            </button>
        </div>

        <button
          onClick={() => {
            void useForTrajectoryTest();
          }}
          disabled={!result || !!error || handoff}
          title="把当前目标中心带入「轨迹测试」，按现有参数自动规划并在 3D 中执行"
          style={{
            ...buttonStyle,
            width: "100%",
            border: 0,
            background: result ? "#ffd166" : "#344656",
            color: result ? "#241b05" : "#bfced9",
            fontWeight: 650,
          }}
        >
          {handoff ? "正在检查轨迹测试后端…" : "用于轨迹测试（带入并规划）"}
        </button>
        {result && (
          <small style={{ color: "#7f96aa" }}>
            带入后会自动按当前半径/仰角/扫掠参数规划；3D 面板同步显示轨迹与机械臂关节运动。
          </small>
        )}
      </div>
    </main>
  );
}

export function initArmgsPanel(context: PanelExtensionContext): () => void {
  return createSyncRoot(<ArmgsPanel context={context} />, context.panelElement);
}

const panelStyle: React.CSSProperties = {
  height: "100%",
  overflow: "auto",
  background: "#101821",
  color: "#ecf4fb",
  font: "14px system-ui",
};

const buttonStyle: React.CSSProperties = {
  padding: 10,
  cursor: "pointer",
  border: "1px solid #2c3f4f",
  borderRadius: 6,
  background: "#1c2a37",
  color: "#dbe7f2",
};
