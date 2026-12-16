# 保底版（不用 3D 打印）

说明文档：[01_Docs/Fallback_Minimal.md](../../01_Docs/Fallback_Minimal.md)

| 文件 | 内容 |
|---|---|
| `fallback_parts.py` | 3 个激光切割件（飞轮 Ø120/Ø100、摆臂、后立板）→ `DXF/`、`STEP/`、`mass_props.json` |
| `render_dxf.py` | DXF 总览图 `DXF/激光切割件总览.png` |
| `build_fallback.py` | 整机简化装配 + 整圈干涉扫描（`干涉检查.md`）+ 渲染（`预览/`），运行：`xvfb-run -a python build_fallback.py` |

依赖：`pip install cadquery ezdxf matplotlib`（渲染另需 vtk，cadquery 自带）。
动力学检查在 `01_Docs/calc/fallback_sim.py`（读 `mass_props.json`）。
