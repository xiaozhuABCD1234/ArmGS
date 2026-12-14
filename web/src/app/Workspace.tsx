import { useCallback, useEffect, useMemo, useState } from "react";
import { useMessagePipeline } from "@lichtblick/suite-base/components/MessagePipeline";

import { updatePanelConfig, type AppState, type PanelId } from "./state";
import { subscribePanelRequests } from "./targetBridge";
import type { PanelAdapter, PanelHostProps } from "./PanelHost";
import PanelHost from "./PanelHost";
import ConnectionBar from "./ConnectionBar";
import { ArmgsPanelAdapter } from "../panels/armgs";
import { SimPanelAdapter } from "../panels/sim";
import { ImagePanelAdapter, ThreeDPanelAdapter } from "../panels/threeD";

const PANEL_TYPES: Record<PanelId, string> = {
  armgs: "armgs",
  threeD: "3D",
  image: "Image",
  sim: "Sim",
};

const PANEL_ADAPTERS: Record<PanelId, PanelAdapter> = {
  armgs: ArmgsPanelAdapter,
  threeD: ThreeDPanelAdapter,
  image: ImagePanelAdapter,
  sim: SimPanelAdapter,
};

type PanePanel = {
  id: PanelId;
  title: string;
  config: Record<string, unknown>;
  adapter: PanelAdapter;
};

export type WorkspaceProps = {
  state: AppState;
  onChange: React.Dispatch<React.SetStateAction<AppState>>;
};

export default function Workspace({ state, onChange }: WorkspaceProps): React.JSX.Element {
  const [split, setSplit] = useState(68);

  // 扫描目标 → 轨迹测试的工作流切换；由面板通过 targetBridge 发起。
  useEffect(
    () =>
      subscribePanelRequests((panel) => {
        onChange((previous) =>
          previous.activePanel === panel ? previous : { ...previous, activePanel: panel },
        );
      }),
    [onChange],
  );

  const panels = useMemo<PanePanel[]>(
    () =>
      state.panels.map((panel) => ({
        ...panel,
        adapter: PANEL_ADAPTERS[panel.id],
      })),
    [state.panels],
  );

  const primary = panels.find((p) => p.id === "threeD") ?? panels[0]!;
  const sidePanels = panels.filter((p) => p.id !== primary.id);
  const secondary =
    sidePanels.find((p) => p.id === state.activePanel) ?? sidePanels[0] ?? primary;

  const updateConfig = useCallback<PanelHostProps["onConfigChange"]>(
    (id, update) => onChange((previous) => updatePanelConfig(previous, id, update)),
    [onChange],
  );

  return (
    <div
      style={{
        display: "grid",
        gridTemplateRows: "44px 1fr",
        height: "100%",
        color: "#dbe7f2",
        background: "#101820",
      }}
    >
      <ConnectionBar />
      <div
        style={{
          display: "grid",
          gridTemplateColumns: `${split}% 6px minmax(0, 1fr)`,
          minHeight: 0,
          minWidth: 0,
        }}
      >
        <Pane panel={primary} onConfigChange={updateConfig} />
        <div
          onPointerDown={(e) => e.currentTarget.setPointerCapture(e.pointerId)}
          onPointerMove={(e) => {
            if (e.currentTarget.hasPointerCapture(e.pointerId)) {
              setSplit(Math.min(88, Math.max(24, (100 * e.clientX) / globalThis.innerWidth)));
            }
          }}
          style={{ cursor: "col-resize", background: "#1d2a36" }}
          title="拖动调整宽度"
        />
        <div
          style={{
            display: "grid",
            gridTemplateRows: "30px minmax(0, 1fr)",
            gridTemplateColumns: "minmax(0, 1fr)",
            minWidth: 0,
            minHeight: 0,
            overflow: "hidden",
          }}
        >
          <nav style={{ display: "flex", gap: 2, background: "#16212b", borderBottom: "1px solid #223140" }}>
            {sidePanels.map((panel) => (
              <button
                key={panel.id}
                onClick={() => onChange((previous) => ({ ...previous, activePanel: panel.id }))}
                style={{
                  padding: "0 14px",
                  border: 0,
                  borderBottom: `2px solid ${panel.id === secondary.id ? "#86e4d2" : "transparent"}`,
                  background: "transparent",
                  color: panel.id === secondary.id ? "#dbe7f2" : "#8ba0b3",
                  fontSize: 12,
                  cursor: "pointer",
                }}
              >
                {panel.title}
              </button>
            ))}
          </nav>
          <Pane panel={secondary} onConfigChange={updateConfig} />
        </div>
      </div>
    </div>
  );
}

type PaneProps = {
  panel: PanePanel;
  onConfigChange: PanelHostProps["onConfigChange"];
};

function Pane({ panel, onConfigChange }: PaneProps): React.JSX.Element {
  // Keep adapter closures and renderer caches scoped to one player session.
  const playerId = useMessagePipeline((state) => state.playerState.playerId);
  return (
    <section
      style={{
        display: "grid",
        gridTemplateRows: "minmax(0, 1fr)",
        gridTemplateColumns: "minmax(0, 1fr)",
        minWidth: 0,
        minHeight: 0,
        overflow: "hidden",
      }}
    >
      <div style={{ position: "relative", minWidth: 0, minHeight: 0, overflow: "hidden" }}>
        <PanelHost
          key={JSON.stringify([playerId, panel.id])}
          panelId={panel.id}
          title={panel.title}
          config={panel.config}
          onConfigChange={onConfigChange}
          adapter={panel.adapter}
          panelType={PANEL_TYPES[panel.id]}
        />
      </div>
    </section>
  );
}
