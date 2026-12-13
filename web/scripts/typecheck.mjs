// 只检查本项目源码的类型。
// third_party/lichtblick 是上游代码，其自身类型由上游负责；
// 我们在浏览器构建里用 esbuild 直接转译，不参与类型裁决。
import { spawnSync } from "node:child_process";
import { fileURLToPath } from "node:url";
import path from "node:path";

// 直接调用本项目的 tsc，不经过 npx。npx 在某些 Node 版本上会额外输出
// UNDICI 警告，之前的实现把这些警告也算成了类型错误。
const tsc = path.resolve(
  path.dirname(fileURLToPath(import.meta.url)),
  "../node_modules/typescript/bin/tsc",
);
const result = spawnSync(process.execPath, [tsc, "--noEmit", "--pretty", "false"], {
  encoding: "utf8",
});

if (result.error) {
  console.error(result.error.message);
  process.exit(1);
}

const lines = `${result.stdout ?? ""}${result.stderr ?? ""}`
  .split("\n")
  .filter((line) => line.trim().length > 0);

const mine = lines.filter(
  (line) => line.includes("error TS") && !line.includes("third_party/lichtblick/"),
);
const vendored = lines.filter(
  (line) => line.includes("error TS") && line.includes("third_party/lichtblick/"),
);

for (const line of mine) {
  console.error(line);
}

if (mine.length > 0) {
  console.error(`\n本项目类型错误 ${mine.length} 处。`);
  process.exit(1);
}

console.log(`本项目源码类型检查通过（忽略上游 ${vendored.length} 处诊断）。`);
