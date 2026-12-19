# 第三轮独立工程评审与复现

基线为 [`c87a7cc`](https://github.com/zzzzz112412/reaction-wheel-pendulum/commit/c87a7cc98281f8d9278d3e4e079f55ef081b967d)，对应主方案 PR #20。五项放行条件尚未全部满足。这里只记录缺陷与复现证据，不改生产固件、CAD、采购清单或 CI。

- [评审报告](report.md) 包含九项整改、十四项历史问题、优先级、建议与放行条件。
- [网格截面表](stl_sections.csv) 记录 19 个 STL 的 43 条射线。沿指定坐标轴读取交点，固定另外两个坐标。
- [原始输出](test_results.txt) 按原测试、补充用例、独立数值模型、非线性扫描的顺序排列。输出对应旧基线，后续修复请单独记录新提交的结果。

## 从仓库根目录复现

在基线加此目录的检出版本中运行。以下是具有 C++17 编译器和 Python 3、NumPy 的 Linux 环境示例。无需连接电机。

```sh
R=01_Docs/reviews/r3
CORE=04_Firmware/lib/MomentumCore/src
OUT=$(mktemp -d)
c++ -std=c++17 -O1 -I"$CORE" "$CORE/MomentumCore.cpp" 04_Firmware/test/host/test_core.cpp -o "$OUT/original"
"$OUT/original"
c++ -std=c++17 -O1 -I"$CORE" "$CORE/MomentumCore.cpp" "$R/repro_r3.cpp" -o "$OUT/probe"
"$OUT/probe"
python3 "$R/recheck_r3.py"
PYTHONPATH=01_Docs/calc python3 "$R/sweep_r3.py"
```

若编译器不提供 M_PI，可增加 `-DM_PI=3.14159265358979323846`。原测试在本轮基线为 62 项通过。[补充用例](repro_r3.cpp) 打印观察结果，即使复现缺陷也可能返回退出码 0。判断时看输出内容，建议在修复分支把下表的期望行为写成带断言的回归测试。

| 检查 | 原版观察 | 修复验收 |
| --- | --- | --- |
| 演示循环跌倒后撤许可再恢复 | 未重新 GO 就进入 SWINGUP | 保持停机，复位后仍须明确启动 |
| 未校零且摆动时确认解缠 | 允许 | 拒绝 |
| 两个有效角度读数相隔 500 ms | 圈数仍已知 | 标记未知并要求重新确认 |
| A 模式点动发生晚拍 | 仍保留回零标记 | 作废位置并重新回零 |
| B 模式脉冲中丢轮速反馈 | 仍使能飞轮 | 关断并报错 |
| 方向测试持续忙 20 s | 仍忙 | 有时限，锁停 |
| 实际朝 +X，初始偏角 +3° / +4° | 进入 SEEK | 不允许进入 SEEK |

## 后续复查

每轮记录提交 SHA、问题编号、改动、运行命令、实际输出和未验证项。先处理报告 P0，再核对 P1。旧用例通过、PR 没有新增评论均不足以证明整机可安全运行。实机功率、制动和装配验收单列。
