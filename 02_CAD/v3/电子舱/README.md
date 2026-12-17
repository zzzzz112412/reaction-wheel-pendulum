# 电子舱（V3）

说明文档：[01_Docs/Electronics_Enclosure.md](../../../01_Docs/Electronics_Enclosure.md)

| 文件 | 内容 |
|---|---|
| `enclosure_v3.py` | CadQuery 参数化模型，所有尺寸在开头。`python enclosure_v3.py` 重新导出 STL / 3MF / DXF / STEP |
| `check_enclosure.py` | 干涉检查：外壳 ↔ V4 板包络、外购件、型材、轴承座、G 字夹、桌面 |
| `render_enclosure.py` | 预览图，`xvfb-run -a python render_enclosure.py`（需要 VTK） |
| `STL/` | 三个打印件（打印方向已摆好） |
| `电子舱_v3_打印.3mf` | 底壳 + 顶盖两个打印件（视窗用亚克力，不打印） |
| `电子舱_视窗片_v3_激光切割.dxf` | 2 mm 亚克力视窗的切割外形 |
| `电子舱_装配_v3.step` | 外壳 + 顶盖 + 视窗 + V4 板包络装配（V3 全局坐标换算见脚本开头） |
| `预览/` | 渲染图 |

环境：`pip install cadquery trimesh networkx lxml`（渲染另需 `vtk`）。
