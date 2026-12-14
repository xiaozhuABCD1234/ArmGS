# 场景资产来源

本目录的小黄鸭与木纹贴图来自 Poly Haven，均为 **CC0 1.0（公有领域贡献）**，可自由使用、修改与再分发；MuJoCo 场景 `sim/model/scene.xml` 只引用本目录中的 OBJ/PNG。

| 文件 | 来源 | 原始资源 | 处理 |
| --- | --- | --- | --- |
| `duck.obj`、`duck_diff.png` | [Poly Haven — Rubber Duck Toy](https://polyhaven.com/a/rubber_duck_toy) | glTF 模型（1k diffuse PNG） | glTF 的 Y-up 顶点转为 Z-up：`(x, y, z) → (x, -z, y)`；单位米；保留 UV 与法线；OBJ 首行注明来源。`duck_diff.png` 为 1024×1024 RGB。 |
| `wood_diff.png` | [Poly Haven — Wood Table 001](https://polyhaven.com/a/wood_table_001) | 1k diffuse PNG | 直接使用，1024×1024 RGB。 |

说明：

- `.jpg` 同源贴图（`duck_diff.jpg`、`wood_diff.jpg`）是下载时的原始 JPEG；场景已改用无损 PNG，已从仓库移除。
- 场景把鸭子按 `scale="0.5 0.5 0.5"` 缩放并放在桌面 `(0.32, 0, 0.007)`，目标中心为 `(0.32, 0, 0.10)`，包围球半径 0.08 m。
- 原始 OBJ 由 `glTF` 转换而来；如需复现，可按上表从 Poly Haven 下载同资源后重做坐标变换。本仓库不包含转换脚本。
- 许可证全文：<https://polyhaven.com/license>。
