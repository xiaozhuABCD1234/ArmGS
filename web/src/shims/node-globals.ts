/**
 * Lichtblick 的 webpack 配置用 ProvidePlugin 注入这几个全局量。
 * esbuild 用 inject 达到相同效果。
 */
import * as React from "react";
import { Buffer as NodeBuffer } from "buffer";
import nodeProcess from "@lichtblick/suite-base/util/process";
import nodeSetImmediate from "@lichtblick/suite-base/util/setImmediate";

export const Buffer = NodeBuffer;
export { React };
export const process = nodeProcess;
export const setImmediate = nodeSetImmediate;
export const global = globalThis;
