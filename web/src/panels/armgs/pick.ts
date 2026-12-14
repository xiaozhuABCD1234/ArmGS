import { toByteArray } from "base64-js";
import { vec3, type mat4 } from "gl-matrix";
export type Pixel = [number, number];
type Stamp = { timestamp: { sec: number; nsec: number } };
type Bytes = string | Uint8Array;
type Messages = {
  color: Stamp & { format: string; data: Bytes };
  depth: Stamp & {
    width: number;
    height: number;
    encoding: string;
    step: number;
    data: Bytes;
  };
  intrinsics: Stamp & { width: number; height: number; K: number[] };
  pick: Stamp & { mm_per_unit: number; wrist: number[]; base_camera: number[] };
};
export type Frame = Pick<Messages, "intrinsics" | "pick"> & { png: Blob; raw: DataView };
export const topics = ["color", "depth", "intrinsics", "pick"].map(
  (n) => "/armgs/" + n,
);
function bytes(data: Bytes) {
  return typeof data === "string" ? toByteArray(data) : new Uint8Array(data);
}
export class Frames {
  pending = new Map<string, Partial<Messages>>();
  push(topic: string, message: unknown): Frame | undefined {
    if (!topics.includes(topic)) return;
    const { sec, nsec } = (message as Stamp).timestamp;
    if (!Number.isInteger(sec) || !Number.isInteger(nsec))
      throw Error("时间戳无效");
    const key = sec + "/" + nsec;
    const parts = this.pending.get(key) ?? {};
    Object.assign(parts, { [topic.slice(7)]: message });
    this.pending.set(key, parts);
    if (this.pending.size > 5)
      this.pending.delete(this.pending.keys().next().value!);
    const { color, depth, intrinsics, pick } = parts;
    if (!color || !depth || !intrinsics || !pick) return;
    this.pending.delete(key);
    const { width, height, K } = intrinsics;
    // 真机桥接发 PNG，MuJoCo 仿真发 JPEG；两者都是合法的 CompressedImage，
    // 点选只关心像素与深度对齐，不关心压缩格式。
    const mime = color.format === "png" ? "image/png" : color.format === "jpeg" ? "image/jpeg" : "";
    const raw = bytes(depth.data);
    if (
      mime === "" ||
      depth.encoding !== "16UC1" ||
      depth.width !== width ||
      depth.height !== height ||
      depth.step !== width * 2 ||
      raw.length !== width * height * 2 ||
      !(
        width > 0 &&
        height > 0 &&
        K[0] > 0 &&
        K[4] > 0 &&
        pick.mm_per_unit > 0
      ) ||
      pick.base_camera.length !== 16 ||
      pick.wrist.length !== 16 ||
      ![...K, ...pick.base_camera, ...pick.wrist, pick.mm_per_unit].every(
        Number.isFinite,
      )
    )
      throw Error("图像或标定参数不匹配");
    // Keep only the compressed image and the decoded depth plane, never base64 URLs.
    // Field name is kept for compatibility; the blob MIME type follows color.format.
    const png = bytes(color.data);
    return {
      intrinsics,
      pick,
      raw: new DataView(raw.buffer, raw.byteOffset, raw.byteLength),
      png: new Blob([png.buffer as ArrayBuffer], { type: mime }),
    };
  }
}
export function point(f: Frame, [u, v]: Pixel) {
  const { width, height, K } = f.intrinsics;
  if (u < 0 || v < 0 || u >= width || v >= height) throw Error("超出图像范围");
  const get = (x: number, y: number) =>
    f.raw.getUint16(2 * (y * width + x), true);
  const center = get(u, v),
    scale = f.pick.mm_per_unit;
  if (!center || center === 65535) throw Error("深度缺失，请重新点选");
  const values: number[] = [];
  let count = 0;
  for (let y = Math.max(v - 2, 0); y <= Math.min(height - 1, v + 2); y++)
    for (let x = Math.max(u - 2, 0); x <= Math.min(width - 1, u + 2); x++) {
      const d = get(x, y);
      count++;
      if (d > 0 && d < 65535 && Math.abs(d - center) * scale <= 10)
        values.push(d);
    }
  if (values.length * 3 < count * 2)
    throw Error("深度不稳定，请避开边缘和反光区域");
  values.sort((a, b) => a - b);
  const z =
    ((values[Math.floor(values.length / 2)] +
      values[Math.floor((values.length - 1) / 2)]) *
      scale) /
    2000;
  return Array.from(
    vec3.transformMat4(
      vec3.create(),
      [((u - K[2]) * z) / K[0], ((v - K[5]) * z) / K[4], z],
      f.pick.base_camera as mat4,
    ),
  );
}
export function target(f: Frame, pixels: Pixel[]) {
  const center = point(f, pixels[0]);
  if (pixels.length === 2) {
    const table = point(f, pixels[1]);
    if (table[2] >= center[2]) throw Error("桌面应低于顶面，请重新选择桌面");
    center[2] = (center[2] + table[2]) / 2;
  }
  if (!center.every(Number.isFinite) || Math.hypot(...center) > 2)
    throw Error("超出规划范围");
  return {
    schema: "armgs.target/1",
    frame: "base",
    center_m: center,
    pixels,
    mode: pixels.length === 2 ? "top_table" : "surface",
    // 桥接与仿真发布的 wrist 都是行主序（与 handeye.json 的 matrix 相同），
    // target.json 也按行主序保存并与标定文件逐元素比对；不要在这里转置。
    // base_camera 则是列主序（供 gl-matrix 的 transformMat4 使用）。
    wrist_matrix: [0, 4, 8, 12].map((i) =>
      Array.from(f.pick.wrist.slice(i, i + 4)),
    ),
  };
}
