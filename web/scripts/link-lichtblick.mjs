// Lichtblick 的源码位于 third_party 子模块中，自身没有 node_modules。
// 建立软链接，让 TypeScript 与 esbuild 能以标准的 Node 解析规则找到本项目的依赖。
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url));
const target = path.resolve(here, "../../third_party/lichtblick");
const link = path.join(target, "node_modules");
const source = path.resolve(here, "../node_modules");

if (!fs.existsSync(target)) {
  console.warn(`跳过：未找到 ${target}，请先执行 git submodule update --init`);
  process.exit(0);
}

try {
  const stat = fs.lstatSync(link);
  if (stat.isSymbolicLink() || stat.isDirectory()) {
    console.log(`已存在：${link}`);
    process.exit(0);
  }
} catch {
  // 不存在，继续创建。
}

fs.symlinkSync(source, link, "junction");
console.log(`已链接 ${link} -> ${source}`);
