import { SimPanel } from "./SimPanel";

export { SimPanel } from "./SimPanel";
export type { SimPanelProps } from "./SimPanel";

export type SimPanelAdapterProps = {
  config: Record<string, unknown>;
  saveConfig: (config: Record<string, unknown>) => void;
};

/**
 * 把仿真控制面板接入 ArmGS 面板宿主。
 * 面板自身只依赖 REST 接口，不依赖 Lichtblick 的 PanelExtensionContext。
 */
export function SimPanelAdapter({ config, saveConfig }: SimPanelAdapterProps): React.JSX.Element {
  return <SimPanel config={config} saveConfig={saveConfig} />;
}

export default SimPanelAdapter;
