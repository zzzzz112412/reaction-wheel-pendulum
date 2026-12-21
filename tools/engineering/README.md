# 每轮工程复核

## 打印包
`python tools/print_package/fit.py` 切取 C05、C23 的装配截面并核对 M5 伸入量；`python tools/print_package/make_print_package.py` 重建 06_Print_Package，回读 3MF 核对 37 种 / 54 件。CI 的 geometry 任务里两条都跑。

新开、重开、转为待审或更新 PR 时，Engineering review 会在 GitHub 托管的 Linux 环境检查该 PR 的 head SHA。也可以在 Actions 手动选择分支运行。新推送会取消同一 PR 尚未完成的旧任务。请使用包含本配置的分支，旧分支先同步主线。打开 PR 的 Checks 或 Actions 对应运行的 Summary，按提交核对各项结果，下载保留 14 天的 review-* 附件。单个任务失败不会取消其余任务。

| 任务 | 自动核验 | 还需独立判断 |
| --- | --- | --- |
| host | 原有 C++ 测试及 10 条补充观察，覆盖掉许可恢复、计圈、点动、丢传感器、回零超时与反向 | 对照状态机与真实队列，核实前置命令是否被接受及故障后输出 |
| firmware | PlatformIO momentum 环境编译、链接 ESP32 主程序 | 不烧录，未验证时序、OTA 或设备行为 |
| electrical | 五个关键 GPIO 与接线说明对应行、图中文字、BOM 位号、保护器件线索 | 图中连线、极性、实物额定、降额、分支短路及回馈实测 |
| control | Ø85 固件增益及 Ø100 文档增益，B/C 固定延时 0–24 ms 谱半径，6/10/20/24 ms 起摆 | A 模式、抖动、测量误差及真实制动能力，Ø100 配置须另核实 |
| rail | 端点采样、导轨检查返回值、开关最坏触发余量、缓冲座孔距 | 实物开关特性、M5 头型、出线与工具路径 |
| geometry | 重建导轨与选定 V4 件，基线 26 个 STL、3 个铜环 DXF，重测 43 条 STL 截面 | 核对截面变化，另查新增件和未覆盖细节，锁块对比沿用第三轮撞击钉包络 |
| assembly85 / assembly100 | 分别建整机、核查设计重叠上限、静态检查与离散运动扫掠 | 核对遗漏件、豁免、实际端点、压缩量及采样点之间的干涉 |

## 判读

构建失败、缺失必需输入、原测试失败、网格无效、包围盒偏差 ≥0.15 mm、相对体积误差 ≥1%、检查器报告干涉、10 ms 标称起摆失败等会使对应任务失败。阈值是回归筛查参数。CadQuery 固定为 2.8.0，避免不同几何内核生成不同摆臂。

**绿色只说明自动断言通过。** 标有“需复核”的观察项仍有可能是阻止放行的严重缺陷，例如恢复许可后自行起摆。截面变化也可能是预期的修复。sections.csv 的历史参照来自 c87a7cc，不能用新结果无条件覆盖。应按 AGENTS.md 逐项复查五项放行条件。任何缺失、跳过、取消或过期的证据均按未验证处理。Codex 评审与 Actions 独立运行，评审可能先结束。没有评论也不能作为采购、送印、上电或运行许可。

## 复现

使用干净的临时工作副本，在仓库根目录按 .github/workflows/engineering-review.yml 中各任务的安装和运行命令执行。Python 3.12 示例为 `python tools/engineering/review.py geometry`。host 先编译两个程序并写入 review-output/probes.txt，再执行 probes。两种整机检查要分开运行，会刷新工作副本中的整机报告。核对本轮附件中的 commit.txt 和 environment.txt。工作流只申请仓库读取权限，无自动合并、发布或设备操作。
