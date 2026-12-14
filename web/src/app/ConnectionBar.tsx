import { useCallback, useEffect, useRef, useState } from "react";

import { usePlayerSelection } from "@lichtblick/suite-base/context/PlayerSelectionContext";
import { useMessagePipeline } from "@lichtblick/suite-base/components/MessagePipeline";
import { PlayerPresence } from "@lichtblick/suite-base/players/types";

const MAX_RETRIES = 10;

function defaultUrl(): string {
  const params = new URLSearchParams(globalThis.location?.search ?? "");
  const explicit = params.get("connect");
  if (explicit) {
    return explicit;
  }
  const host = globalThis.location?.hostname ?? "127.0.0.1";
  return `ws://${host === "localhost" ? "127.0.0.1" : host}:8765`;
}

/**
 * 顶部连接条。
 * 页面加载后自动连接 `?connect=` 指定的地址，缺省为同级主机的 8765 端口；
 * 连接失败会按退避自动重试，也可以手动点「连接」。
 * 用 `?autoconnect=0` 关闭自动连接。
 */
export default function ConnectionBar(): React.JSX.Element {
  const { selectSource, selectedSource } = usePlayerSelection();
  const presence = useMessagePipeline((state) => state.playerState.presence);
  const [url, setUrl] = useState(defaultUrl);
  const [manual, setManual] = useState(false);
  const retries = useRef(0);
  const timer = useRef<ReturnType<typeof setTimeout>>();

  const connect = useCallback(
    (target: string) => {
      selectSource("foxglove-websocket", { type: "connection", params: { url: target } });
    },
    [selectSource],
  );

  // 首次进入自动连接一次。
  useEffect(() => {
    const params = new URLSearchParams(globalThis.location?.search ?? "");
    if (params.get("autoconnect") === "0" || selectedSource) {
      return;
    }
    connect(defaultUrl());
    // 只在挂载时执行，依赖有意留空。
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  // 连接失败后退避重试，直到成功或用尽次数。
  useEffect(() => {
    if (presence !== PlayerPresence.ERROR) {
      if (presence === PlayerPresence.PRESENT || presence === PlayerPresence.BUFFERING) {
        retries.current = 0;
      }
      return;
    }
    if (retries.current >= MAX_RETRIES) {
      return;
    }
    const wait = Math.min(5000, 500 * 2 ** retries.current);
    timer.current = setTimeout(() => {
      retries.current += 1;
      connect(url);
    }, wait);
    return () => clearTimeout(timer.current);
  }, [presence, url, connect]);

  const status = describe(presence, selectedSource != undefined, retries.current, manual);

  return (
    <div
      style={{
        display: "flex",
        alignItems: "center",
        gap: 10,
        padding: "0 12px",
        background: "#16212b",
        borderBottom: "1px solid #223140",
      }}
    >
      <strong style={{ fontSize: 13, letterSpacing: 0.6 }}>ArmGS</strong>
      <span style={{ fontSize: 12, color: status.color, minWidth: 96 }}>{status.text}</span>
      <input
        value={url}
        onChange={(event) => setUrl(event.target.value)}
        spellCheck={false}
        style={inputStyle}
        aria-label="WebSocket 地址"
      />
      <button
        onClick={() => {
          setManual(true);
          retries.current = 0;
          connect(url);
        }}
        style={buttonStyle}
      >
        {status.text === "已连接" ? "重连" : "连接"}
      </button>
    </div>
  );
}

function describe(
  presence: PlayerPresence,
  hasSource: boolean,
  retries: number,
  manual: boolean,
): { text: string; color: string } {
  switch (presence) {
    case PlayerPresence.PRESENT:
    case PlayerPresence.BUFFERING:
      return { text: "已连接", color: "#75ddca" };
    case PlayerPresence.INITIALIZING:
      return { text: "连接中…", color: "#ffd166" };
    case PlayerPresence.RECONNECTING:
      return { text: "重新连接…", color: "#ffd166" };
    case PlayerPresence.ERROR:
      return {
        text: retries >= MAX_RETRIES ? "连接失败" : "重试中…",
        color: "#ff8a80",
      };
    case PlayerPresence.NOT_PRESENT:
    default:
      return { text: hasSource || manual ? "等待数据" : "未连接", color: "#8ba0b3" };
  }
}

const inputStyle: React.CSSProperties = {
  flex: 1,
  minWidth: 160,
  maxWidth: 420,
  padding: "4px 8px",
  fontSize: 12,
  color: "#dbe7f2",
  background: "#0d151d",
  border: "1px solid #263644",
  borderRadius: 4,
  fontFamily: "monospace",
};

const buttonStyle: React.CSSProperties = {
  padding: "4px 14px",
  fontSize: 12,
  color: "#0d2726",
  background: "#86e4d2",
  border: 0,
  borderRadius: 4,
  cursor: "pointer",
};
