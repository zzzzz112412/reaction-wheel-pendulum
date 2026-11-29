# V3 的 SolidWorks API 脚本

这些脚本生成了 `02_CAD/v3` 里的全部零件和装配，也做了扫描、质量计算和 STL 导出。12 月定稿时改尺寸，直接改脚本里的数字然后重跑，比在 SolidWorks 里一个个改草图快。

运行（PowerShell）：

```powershell
& .\run.ps1 .\j_parts.cs .\out_parts.txt
```

`run.ps1` 会把 `SwH.cs`（辅助函数）和任务文件拼在一起，用 `Add-Type` 编译，然后连接 SolidWorks。如果 SolidWorks 没开，它会在后台隐藏启动一个，**用完记得在任务管理器里结束 SLDWORKS**。

| 文件 | 做什么 |
|---|---|
| `SwH.cs` | 辅助函数：草图（用模型坐标写，自动换算到草图坐标）、拉伸（凸台和切除方向已经验证过）、绕 Z 轴旋转、报告质量和包围盒 |
| `j_parts.cs` | 建全部零件。坐标：Z 是转轴，向外为正；原点在臂毂内端面中心；Y 向上 |
| `j_asm.cs` | 建 `转动组件_v3` 和 `整体_v3`，加两个配合 |
| `j_sweep.cs` | ±180° 每 10° 一个位置，逐对算最小距离（结果：`out_sweep.txt`） |
| `j_mass.cs` | 质量、质心、J_p、轴承受力（结果：`out_mass.txt`）。开头那段是给已有零件追加“凸台/垫片改 Ø9.8”的切除；现在 `j_parts.cs` 里已经直接是 Ø9.8，重建零件以后这段可以删掉 |
| `j_stl.cs` | 记下当前 STL 设置，改成 0.01 mm / 2°，导出，再恢复原设置 |
| `j_img.cs` | 隐藏桌面，出预览图 |

注意：

- **重建零件会生成新文件。** SolidWorks 会提示装配里引用的零件 ID 不一致，所以重建零件以后要把 `j_asm.cs` 也重跑一遍。
- 隐藏模式下，SolidWorks 的干涉检查接口（`GetInterferences`）返回空值，所以扫描用的是 `ClosestDistance`。这个方法验证过：贴在一起的零件返回 0。
- 中文版 SolidWorks 的基准面名称是“前视基准面 / 上视基准面 / 右视基准面”；标准视图用数字 ID（7 = 等轴测）。
- C# 编译器是 C# 5：不支持 `out var`；`using` 只能放在 `SwH.cs` 的开头。
