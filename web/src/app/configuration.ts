import type {
  AppConfigurationValue,
  ChangeHandler,
  IAppConfiguration,
} from "@lichtblick/suite-base/context/AppConfigurationContext";

/** 基于 localStorage 的应用配置，供 Lichtblick 面板读取主题等设置。 */
export class LocalStorageAppConfiguration implements IAppConfiguration {
  private readonly listeners = new Map<string, Set<ChangeHandler>>();

  public get(key: string): AppConfigurationValue {
    try {
      const raw = globalThis.localStorage?.getItem(key);
      return raw == undefined ? undefined : (JSON.parse(raw) as AppConfigurationValue);
    } catch {
      return undefined;
    }
  }

  public async set(key: string, value: AppConfigurationValue): Promise<void> {
    if (value === undefined) {
      globalThis.localStorage?.removeItem(key);
    } else {
      const raw = JSON.stringify(value);
      if (raw != undefined) {
        globalThis.localStorage?.setItem(key, raw);
      }
    }
    for (const cb of this.listeners.get(key) ?? []) {
      cb(value);
    }
  }

  public addChangeListener(key: string, cb: ChangeHandler): void {
    const set = this.listeners.get(key) ?? new Set<ChangeHandler>();
    set.add(cb);
    this.listeners.set(key, set);
  }

  public removeChangeListener(key: string, cb: ChangeHandler): void {
    this.listeners.get(key)?.delete(cb);
  }
}
