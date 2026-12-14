import { useCallback, useEffect, useRef, useState } from "react";

import { fetchSimState, POLL_INTERVAL_MS, type SimState } from "./api";

export type ConnectionState = "connecting" | "online" | "offline";

export type SimStateHandle = {
  state: SimState | undefined;
  connection: ConnectionState;
  /** 最近一次轮询失败的说明；恢复在线后清空。 */
  pollError: string;
  /** 立即刷新一次（命令执行后使用），返回最新状态；失败时返回 undefined。 */
  refresh: () => Promise<SimState | undefined>;
};

/**
 * 轮询 GET /api/state。上一次请求结束后才安排下一次，避免后端变慢时请求堆积；
 * apiBase 变化或卸载时中止在途请求。
 */
export function useSimState(apiBase: string): SimStateHandle {
  const [state, setState] = useState<SimState | undefined>(undefined);
  const [connection, setConnection] = useState<ConnectionState>("connecting");
  const [pollError, setPollError] = useState("");
  const refreshRef = useRef<() => Promise<SimState | undefined>>(async () => undefined);

  useEffect(() => {
    let cancelled = false;
    let timer: ReturnType<typeof setTimeout> | undefined;
    let inFlight = false;
    const controller = new AbortController();

    setState(undefined);
    setConnection("connecting");
    setPollError("");

    const apply = (next: SimState): SimState => {
      if (!cancelled) {
        setState(next);
        setConnection("online");
        setPollError("");
      }
      return next;
    };
    const fail = (error: unknown): void => {
      if (cancelled) {
        return;
      }
      setConnection("offline");
      setPollError(error instanceof Error ? error.message : String(error));
    };
    const tick = async (): Promise<void> => {
      if (cancelled || inFlight) {
        return;
      }
      inFlight = true;
      try {
        apply(await fetchSimState(apiBase, controller.signal));
      } catch (error) {
        if (!controller.signal.aborted) {
          fail(error);
        }
      } finally {
        inFlight = false;
        if (!cancelled) {
          timer = setTimeout(() => {
            void tick();
          }, POLL_INTERVAL_MS);
        }
      }
    };

    void tick();
    refreshRef.current = async (): Promise<SimState | undefined> => {
      if (cancelled) {
        return undefined;
      }
      try {
        return apply(await fetchSimState(apiBase, controller.signal));
      } catch (error) {
        if (!controller.signal.aborted) {
          fail(error);
        }
        return undefined;
      }
    };

    return () => {
      cancelled = true;
      controller.abort();
      if (timer != undefined) {
        clearTimeout(timer);
      }
    };
  }, [apiBase]);

  const refresh = useCallback(() => refreshRef.current(), []);
  return { state, connection, pollError, refresh };
}
