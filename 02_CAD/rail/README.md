# 导轨小车打印件（v1）

一台机器三种模式（A 飞轮 / B 小车 / C 两个一起）的导轨部分。接口尺寸、装配和调试见 [01_Docs/Rail_Interface.md](../../01_Docs/Rail_Interface.md)。

- `rail_v1.py`：CadQuery 模型。所有接口尺寸在文件开头。`python rail_v1.py` 重新导出 `STL/` 和 `导轨_总装_v1.step`，并把小车从 −155 走到 +155 mm 做干涉检查。
- `render_rail.py`：预览图（`xvfb-run -a python render_rail.py`），输出到 `预览/`。图里半透明的是电子舱、轴承座、G 字夹、拖链的包络。
- `annotate_rail.py`：带中文标注的说明图（`预览/导轨_说明_斜视.png`、`导轨_说明_俯视.png`）。
- `STL/`：打印件，黑色树脂 SLA，实心，不缩放。
- `rail_cosmetics.py`（第 2 轮）：外观件——电机罩、2040 前面的刻度尺（两段）、带指针的小车转接板 v2（替代 v1）。`python rail_cosmetics.py` 导出 `STL/*_v2.stl`。造型规则见 [01_Docs/Design_Language.md](../../01_Docs/Design_Language.md)。
- 整机（摆 + 电子舱 + 导轨，真实几何）的干涉扫描和渲染在 [02_CAD/整机/](../整机/)。
- `rail_cosmetics.py` 第 4 轮加 `clamp_pad()`（F 夹垫块，STL/F夹垫块_v2.stl）和 `fclamp_env()`（F 夹最坏情况外形，只查干涉）。夹子位置 X −375、+290。
