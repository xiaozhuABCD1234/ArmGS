import FoxgloveWebSocketDataSourceFactory from "@lichtblick/suite-base/dataSources/FoxgloveWebSocketDataSourceFactory";
import McapLocalDataSourceFactory from "@lichtblick/suite-base/dataSources/McapLocalDataSourceFactory";

/** ArmGS 桥接使用 Foxglove WebSocket 协议；回放走本地 MCAP。 */
export const playerSources = [
  new FoxgloveWebSocketDataSourceFactory(),
  new McapLocalDataSourceFactory(),
];
