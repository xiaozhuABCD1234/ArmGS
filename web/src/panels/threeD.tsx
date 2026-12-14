import { useMemo } from "react";
import { useSnackbar } from "notistack";
import type { DeepPartial } from "ts-essentials";

import type { PanelExtensionContext } from "@lichtblick/suite";
import { useCrash } from "@lichtblick/hooks";
import { CaptureErrorBoundary } from "@lichtblick/suite-base/components/CaptureErrorBoundary";
import {
  ForwardAnalyticsContextProvider,
  useForwardAnalytics,
} from "@lichtblick/suite-base/components/ForwardAnalyticsContextProvider";
import { PanelExtensionAdapter } from "@lichtblick/suite-base/components/PanelExtensionAdapter";
import { INJECTED_FEATURE_KEYS, useAppContext } from "@lichtblick/suite-base/context/AppContext";
import { useExtensionCatalog } from "@lichtblick/suite-base/context/ExtensionCatalogContext";
import { createSyncRoot } from "@lichtblick/suite-base/panels/createSyncRoot";
import { ThreeDeeRender } from "@lichtblick/suite-base/panels/ThreeDeeRender/ThreeDeeRender";
import type { InterfaceMode } from "@lichtblick/suite-base/panels/ThreeDeeRender/types";
import type { SceneExtensionConfig } from "@lichtblick/suite-base/panels/ThreeDeeRender/SceneExtensionConfig";
import type { SaveConfig } from "@lichtblick/suite-base/types/panels";

import { JointStateAnimator } from "./jointStates";

type AdapterProps = {
  config: Record<string, unknown>;
  saveConfig: SaveConfig<Record<string, unknown>>;
};

/**
 * 直接托管 Lichtblick 的 3D 渲染组件。
 * 与 Lichtblick 自带 index.tsx 的差别仅在于不使用 mosaic 的 Panel 外壳。
 */
function makeAdapter(interfaceMode: InterfaceMode) {
  return function ThreeDAdapter({ config, saveConfig }: AdapterProps): React.JSX.Element {
    const crash = useCrash();
    const { enqueueSnackbar } = useSnackbar();
    const forwardedAnalytics = useForwardAnalytics();
    const { injectedFeatures } = useAppContext();
    const customCameraModels = useExtensionCatalog((state) => state.installedCameraModels);

    // 注册 ArmGS 自己的关节动画扩展；同时保留插件注入的扩展配置。
    // Lichtblick 自带的 Urdfs 只把 joint_states 显示在设置里，不会驱动 3D 姿态。
    const customSceneExtensions = useMemo<DeepPartial<SceneExtensionConfig> | undefined>(() => {
      const injected =
        injectedFeatures?.availableFeatures[INJECTED_FEATURE_KEYS.customSceneExtensions]
          ?.customSceneExtensions;
      return {
        ...injected,
        extensionsById: {
          ...injected?.extensionsById,
          [JointStateAnimator.extensionId]: {
            init: (renderer) => new JointStateAnimator(renderer),
            supportedInterfaceModes: ["3d"],
          },
        },
      };
    }, [injectedFeatures]);

    const initPanel = useMemo(
      () =>
        (context: PanelExtensionContext): (() => void) =>
          createSyncRoot(
            <CaptureErrorBoundary onError={crash}>
              <ForwardAnalyticsContextProvider forwardedAnalytics={forwardedAnalytics}>
                <ThreeDeeRender
                  context={context as never}
                  interfaceMode={interfaceMode}
                  testOptions={{}}
                  customSceneExtensions={customSceneExtensions}
                  customCameraModels={customCameraModels as never}
                  enqueueSnackbarFromParent={(message, variant) => {
                    enqueueSnackbar(message, { variant: variant ?? "default" });
                  }}
                />
              </ForwardAnalyticsContextProvider>
            </CaptureErrorBoundary>,
            context.panelElement,
          ),
      [crash, forwardedAnalytics, interfaceMode, customSceneExtensions, customCameraModels],
    );

    return (
      <PanelExtensionAdapter
        config={config}
        saveConfig={saveConfig}
        initPanel={initPanel}
        highestSupportedConfigVersion={1}
      />
    );
  };
}

export const ThreeDPanelAdapter = makeAdapter("3d");
export const ImagePanelAdapter = makeAdapter("image");
