// ArmGS 调试上位机构建脚本。
// 直接消费 third_party/lichtblick 的 TypeScript 源码，不修改该子模块。
import esbuild from "esbuild";
import fs from "node:fs";
import { createHash } from "node:crypto";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { createRequire } from "node:module";

const here = path.dirname(fileURLToPath(import.meta.url));
const LB = path.resolve(here, "../third_party/lichtblick");
const pkg = (name) => path.join(LB, "packages", name);
const watch = process.argv.includes("--watch");
const serve = process.argv.includes("--serve");

/** Lichtblick 的 workspace 包没有构建产物，直接指向源码目录。 */
const alias = {
  "@lichtblick/suite-base": path.join(pkg("suite-base"), "src"),
  "@lichtblick/suite": pkg("suite"),
  "@lichtblick/hooks": pkg("hooks"),
  "@lichtblick/log": pkg("log"),
  "@lichtblick/message-path": pkg("message-path"),
  "@lichtblick/mcap-support": pkg("mcap-support"),
  "@lichtblick/den": pkg("den"),
  "@lichtblick/theme": pkg("theme"),
  "@lichtblick/comlink-transfer-handlers": pkg("comlink-transfer-handlers"),
};

/** 源码里使用 webpack 的 `?raw` 查询语法，esbuild 需要插件模拟。 */
const rawQueryPlugin = {
  name: "lichtblick-raw-query",
  setup(build) {
    build.onResolve({ filter: /\?raw$/ }, (args) => {
      const specifier = args.path.replace(/\?raw$/, "");
      try {
        return {
          path: createRequire(path.join(LB, "package.json")).resolve(specifier, {
            paths: [args.resolveDir, path.join(here, "node_modules")],
          }),
          namespace: "lichtblick-raw",
        };
      } catch {
        return undefined;
      }
    });
    build.onLoad({ filter: /.*/, namespace: "lichtblick-raw" }, (args) => ({
      contents: fs.readFileSync(args.path, "utf8"),
      loader: "text",
    }));
  },
};

/**
 * 把只有桌面端才有的 Node 内置模块替换成浏览器可用的空实现。
 * 直接标成 external 会在浏览器里留下无法解析的裸导入，导致整个模块加载失败。
 */
const nodeBuiltinPlugin = {
  name: "node-builtins",
  setup(build) {
    const builtins = /^(node:)?(fs|path|electron|os|child_process|worker_threads|module)$/;
    build.onResolve({ filter: builtins }, (args) => ({
      path: args.path.replace(/^node:/, ""),
      namespace: "node-builtin",
    }));
    build.onLoad({ filter: /.*/, namespace: "node-builtin" }, (args) => {
      if (args.path === "path") {
        return {
          contents: `
            export function extname(p) {
              const base = String(p).split(/[\\/]/).pop() ?? "";
              const i = base.lastIndexOf(".");
              return i <= 0 ? "" : base.slice(i);
            }
            export function basename(p) {
              return String(p).split(/[\\/]/).pop() ?? "";
            }
            export function dirname(p) {
              const parts = String(p).split(/[\\/]/);
              parts.pop();
              return parts.join("/") || ".";
            }
            export function join(...parts) {
              return parts.filter((p) => p != undefined && p !== "").join("/").replace(/\\/+/g, "/");
            }
            export function resolve(...parts) { return join(...parts); }
            export const sep = "/";
            export default { extname, basename, dirname, join, resolve, sep };
          `,
          loader: "js",
        };
      }
      return {
        contents: "export default {}; export const promises = {};",
        loader: "js",
      };
    });
  },
};

/**
 * Lichtblick 用 webpack 的 `new Worker(new URL("./worker", import.meta.url))` 写法。
 * esbuild 不会把这种写法当作入口打包，这里改写成构建产物里的固定路径。
 */
const workerUrlPlugin = {
  name: "lichtblick-worker-url",
  setup(build) {
    build.onLoad(
      { filter: /FoxgloveWebSocketPlayer[\\/]WorkerSocketAdapter\.ts$/ },
      async (args) => {
        const source = await fs.promises.readFile(args.path, "utf8");
        const patched = source.replace(
          /new Worker\(new URL\("\.\/worker",\s*import\.meta\.url\)\)/,
          'new Worker("/foxglove-ws.js", { type: "module" })',
        );
        if (patched === source) {
          console.warn("worker 路径改写未命中，请检查上游写法是否变化");
        }
        return { contents: patched, loader: "ts" };
      },
    );
  },
};

/**
 * Lichtblick 的 ImageRenderable 在帧尺寸不变时会直接 `canvasTexture.image = decodedImage`，
 * 换下来的旧 ImageBitmap 从不 `close()`。Firefox 不会立刻回收这些解码位图（计入图像缓存/显存），
 * 于是每来一帧就漏一张 RGB 位图，长时间显示彩色图后上位机内存持续膨胀（实测可达数 GB）。
 * 子模块只读，这里在构建期给上游源码补上 close()。
 */
const imageBitmapClosePlugin = {
  name: "lichtblick-image-bitmap-close",
  setup(build) {
    build.onLoad({ filter: /renderables[\\/]Images[\\/]ImageRenderable\.ts$/ }, async (args) => {
      const source = await fs.promises.readFile(args.path, "utf8");
      const from = `      } else {
        canvasTexture.image = decodedImage;
        canvasTexture.needsUpdate = true;
      }`;
      const to = `      } else {
        // ArmGS: 替换贴图前先释放上一帧的位图，否则每帧漏一张(见 ArmGS web/build.mjs)。
        if (canvasTexture.image instanceof ImageBitmap && canvasTexture.image !== decodedImage) {
          canvasTexture.image.close();
        }
        canvasTexture.image = decodedImage;
        canvasTexture.needsUpdate = true;
      }`;
      const patched = source.replace(from, to);
      if (patched === source) {
        throw Error("ImageBitmap close 补丁未命中，请检查 Lichtblick 上游写法是否变化");
      }
      return { contents: patched, loader: "ts" };
    });
  },
};

/** 把 .wasm 作为独立资源输出，并返回可 fetch 的 URL。 */
const wasmPlugin = {
  name: "wasm-url",
  setup(build) {
    build.onResolve({ filter: /\.wasm$/ }, (args) => {
      if (args.path.startsWith("data:")) {
        return undefined;
      }
      return {
        path: createRequire(path.join(LB, "package.json")).resolve(args.path, {
          paths: [args.resolveDir, path.join(here, "node_modules")],
        }),
        namespace: "wasm-url",
      };
    });
    build.onLoad({ filter: /.*/, namespace: "wasm-url" }, (args) => {
      const name = `wasm/${path.basename(args.path)}`;
      const out = path.join(here, "dist", name);
      fs.mkdirSync(path.dirname(out), { recursive: true });
      fs.copyFileSync(args.path, out);
      return { contents: `export default ${JSON.stringify("/" + name)};`, loader: "js" };
    });
  },
};

const options = {
  entryPoints: {
    app: path.join(here, "src/main.tsx"),
    // Lichtblick 的 WebSocket 播放器把连接放在 worker 里，需要单独出一份
    "workers/foxglove-ws": path.join(here, "src/workers/foxglove-ws.ts"),
  },
  bundle: true,
  platform: "browser",
  format: "esm",
  target: ["chrome110", "firefox110", "safari16"],
  outdir: path.join(here, "dist"),
  entryNames: "[name]",
  chunkNames: "chunks/[name]-[hash]",
  splitting: true,
  assetNames: "assets/[name]-[hash]",
  jsx: "automatic",
  sourcemap: true,
  loader: {
    ".png": "dataurl",
    ".jpg": "dataurl",
    ".gif": "dataurl",
    ".svg": "dataurl",
    ".woff": "dataurl",
    ".woff2": "dataurl",
    ".ttf": "file",
    ".glb": "file",
    ".bin": "file",
    ".ne": "text",
    ".md": "text",
    ".template": "text",
  },
  // 对应 Lichtblick webpack 配置里的 DefinePlugin 与 ProvidePlugin。
  define: {
    "process.env.NODE_ENV": JSON.stringify(watch ? "development" : "production"),
    ReactNull: "null",
    LICHTBLICK_SUITE_VERSION: JSON.stringify("armgs"),
    API_URL: "undefined",
    DEV_WORKSPACE: "undefined",
    OTLP_ENDPOINT: "undefined",
    __filename: JSON.stringify("armgs"),
    __dirname: JSON.stringify("/"),
  },
  inject: [path.join(here, "src/shims/node-globals.ts")],
  // Lichtblick 源码位于 third_party 下，自身没有 node_modules。
  // 让所有裸导入都从本项目的 node_modules 解析。
  nodePaths: [path.join(here, "node_modules")],

  alias,
  plugins: [
    rawQueryPlugin,
    wasmPlugin,
    nodeBuiltinPlugin,
    workerUrlPlugin,
    imageBitmapClosePlugin,
  ],
  logLevel: "info",
  metafile: true,
};

/** 复制静态资源。 */
function copyStatic() {
  const dist = path.join(here, "dist");
  fs.mkdirSync(dist, { recursive: true });
  let html = fs.readFileSync(path.join(here, "index.html"), "utf8");
  if (!watch && !serve) {
    const version = createHash("sha256").update(fs.readFileSync(path.join(dist, "app.js"))).digest("hex").slice(0, 12);
    html = html.replace('src="app.js"', 'src="app.js?v=' + version + '"');
  }
  fs.writeFileSync(path.join(dist, "index.html"), html);
}

/**
 * 把桥接脚本及其 npm 依赖打成一个文件，发布包只需要 Node.js 22，
 * 不需要在设备上安装 node_modules。开发时仍直接运行 bridge.mjs。
 */
async function buildBridge() {
  await esbuild.build({
    entryPoints: [path.join(here, "bridge.mjs")],
    outfile: path.join(here, "dist", "bridge.mjs"),
    bundle: true,
    platform: "node",
    format: "esm",
    target: "node22",
    // ws 和 cbor-x 的可选原生加速模块，缺失时自动回退到纯 JS。
    external: ["bufferutil", "utf-8-validate", "cbor-extract"],
    banner: {
      js: "import { createRequire as __armgsCreateRequire } from 'node:module'; const require = __armgsCreateRequire(import.meta.url);",
    },
    sourcemap: false,
    logLevel: "warning",
  });
}

if (watch || serve) {
  const ctx = await esbuild.context(options);
  await ctx.watch();
  copyStatic();
  if (serve) {
    const { host, port } = await ctx.serve({ servedir: path.join(here, "dist"), port: 8090 });
    console.log(`ArmGS 上位机: http://${host}:${port}/`);
  }
} else {
  const result = await esbuild.build(options);
  copyStatic();
  await buildBridge();
  const bytes = Object.values(result.metafile.outputs).reduce((sum, o) => sum + o.bytes, 0);
  console.log(`构建完成: dist/ (${(bytes / 1024 / 1024).toFixed(2)} MB)`);
}
