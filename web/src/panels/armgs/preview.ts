import type { Frame } from "./pick";

/** One decoder, one pending frame. Never pair a click with a frame that hasn't been painted. */
export class Preview {
  displayed?: Frame;
  private pending?: Frame;
  private decoding = false;
  private generation = 0;
  private paused = false;

  constructor(
    private readonly canvas: HTMLCanvasElement,
    private readonly report: (error: string) => void,
  ) {}

  push(frame: Frame) {
    this.pending = frame;
    void this.paint();
  }

  freeze() {
    this.paused = true;
  }

  resume() {
    this.paused = false;
    void this.paint();
  }

  clear() {
    this.generation++;
    this.pending = undefined;
    this.displayed = undefined;
    this.paused = false;
    this.canvas.width = 0;
  }

  private async paint() {
    if (this.decoding || this.paused || !this.pending) return;
    this.decoding = true;
    const generation = this.generation;
    const frame = this.pending;
    this.pending = undefined;
    let bitmap: ImageBitmap | undefined;
    try {
      bitmap = await createImageBitmap(frame.png);
      if (generation !== this.generation) return;
      if (this.paused) {
        this.pending ??= frame;
        return;
      }
      const { width, height } = frame.intrinsics;
      if (bitmap.width !== width || bitmap.height !== height) {
        throw Error("彩色图与深度尺寸不一致");
      }
      const canvas = this.canvas;
      if (canvas.width !== width) canvas.width = width;
      if (canvas.height !== height) canvas.height = height;
      const ctx = canvas.getContext("2d", { alpha: false });
      if (!ctx) throw Error("无法显示彩色图");
      ctx.drawImage(bitmap, 0, 0);
      this.displayed = frame;
      this.report("");
    } catch (error) {
      if (generation === this.generation) this.report((error as Error).message);
    } finally {
      bitmap?.close();
      this.decoding = false;
      if (this.pending) void this.paint();
    }
  }
}
