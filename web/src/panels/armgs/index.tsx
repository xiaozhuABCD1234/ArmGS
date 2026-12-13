import { PanelExtensionAdapter } from "@lichtblick/suite-base/components/PanelExtensionAdapter";

import { initArmgsPanel } from "./Panel";

export { ArmgsPanel, initArmgsPanel } from "./Panel";

/** 把点选面板包装成 Lichtblick 的 PanelExtensionAdapter 适配器。 */
export function ArmgsPanelAdapter({
  config,
  saveConfig,
}: {
  config: Record<string, unknown>;
  saveConfig: (config: Record<string, unknown>) => void;
}): React.JSX.Element {
  return (
    <PanelExtensionAdapter
      config={config}
      saveConfig={saveConfig as never}
      initPanel={initArmgsPanel}
      highestSupportedConfigVersion={1}
    />
  );
}
