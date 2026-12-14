import { useCallback, useMemo } from "react";

import PanelContext from "@lichtblick/suite-base/components/PanelContext";
import { PanelStateContextProvider } from "@lichtblick/suite-base/providers/PanelStateContextProvider";
import type { SaveConfig } from "@lichtblick/suite-base/types/panels";

import type { PanelId } from "./state";
import MosaicCompat from "./MosaicCompat";

const noop = () => undefined;

export type PanelAdapterProps = {
  config: Record<string, unknown>;
  saveConfig: SaveConfig<Record<string, unknown>>;
};

export type PanelAdapter = (props: PanelAdapterProps) => React.JSX.Element;

export type PanelHostProps = {
  panelId: PanelId;
  title: string;
  config: Record<string, unknown>;
  onConfigChange: (id: PanelId, update: Parameters<PanelAdapterProps["saveConfig"]>[0]) => void;
  adapter: PanelAdapter;
  /** Lichtblick 内部用于查找面板类型（工具栏图标、默认标题）。 */
  panelType: string;
};

/**
 * 为 Lichtblick 面板提供 PanelContext、面板状态与配置持久化，
 * 但不引入 mosaic 布局系统，布局由 ArmGS 自己控制。
 */
export default function PanelHost({
  panelId,
  title,
  config,
  onConfigChange,
  adapter: Adapter,
  panelType,
}: PanelHostProps): React.JSX.Element {
  // PanelExtensionAdapter treats callback identity changes as a new panel.
  const saveConfig = useCallback<PanelAdapterProps["saveConfig"]>(
    (update) => onConfigChange(panelId, update),
    [panelId, onConfigChange],
  );

  const panelContext = useMemo(
    () => ({
      id: `${panelType}!${panelId}`,
      title,
      type: panelType,
      config,
      saveConfig,
      updatePanelConfigs: noop,
      openSiblingPanel: noop,
      replacePanel: noop,
      enterFullscreen: noop,
      exitFullscreen: noop,
      isFullscreen: false,
      setHasFullscreenDescendant: noop,
      setMessagePathDropConfig: noop,
      logError: (message: string, error?: Error) => {
        console.error(`[${panelId}] ${message}`, error);
      },
    }),
    [panelId, panelType, title, config, saveConfig],
  );

  return (
    <PanelContext.Provider value={panelContext as never}>
      <PanelStateContextProvider>
        <MosaicCompat panelType={panelType}>
          <Adapter config={config} saveConfig={saveConfig} />
        </MosaicCompat>
      </PanelStateContextProvider>
    </PanelContext.Provider>
  );
}
