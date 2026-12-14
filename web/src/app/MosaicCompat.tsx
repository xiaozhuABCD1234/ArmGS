import { useMemo } from "react";
import { MosaicContext, MosaicWindowContext } from "react-mosaic-component";
import type { MosaicKey, MosaicNode, MosaicPath } from "react-mosaic-component/lib/types";

/**
 * Lichtblick 的面板工具栏会读取 mosaic 的上下文来摆放「拆分/移除」等操作。
 * ArmGS 的布局由自己管理，这里提供最小可用的替身，
 * 让工具栏能正常渲染，同时让不适用的布局操作变成空操作。
 */
export default function MosaicCompat({
  panelType,
  children,
}: React.PropsWithChildren<{ panelType: string }>): React.JSX.Element {
  const noop = () => {
    console.warn("ArmGS: 布局操作由 ArmGS 管理，Lichtblick 的 mosaic 操作已忽略");
  };

  const mosaicValue = useMemo(
    () => ({
      mosaicId: "armgs",
      blueprintNamespace: "bp4",
      mosaicActions: {
        getRoot: () => `${panelType}!armgs` as unknown as MosaicNode<MosaicKey>,
        expand: noop,
        remove: noop,
        hide: noop,
        updateTree: noop,
        add: noop,
        replaceWith: noop,
      },
    }),
    [panelType],
  );

  const windowValue = useMemo(
    () => ({
      blueprintNamespace: "bp4",
      mosaicWindowActions: {
        getPath: () => [] as MosaicPath,
        split: noop,
        replaceWithNewPanel: noop,
        setAdditionalControlsOpen: noop,
        connectDragSource: (element: React.ReactElement) => element,
      },
    }),
    [],
  );

  return (
    <MosaicContext.Provider value={mosaicValue as never}>
      <MosaicWindowContext.Provider value={windowValue as never}>
        {children}
      </MosaicWindowContext.Provider>
    </MosaicContext.Provider>
  );
}
