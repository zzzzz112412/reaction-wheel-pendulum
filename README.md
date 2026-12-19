# MOMENTUM · 三模式动量轮倒立摆

个人项目：一台机器，三种玩法。单轴反作用轮倒立摆骑在一条直线导轨上，固件切换：

| 模式 | 小车 | 飞轮 | 看点 |
|---|---|---|---|
| **A** | 锁住 | 起摆 + 平衡 | 反作用轮倒立摆（不装导轨也能单独用） |
| **B** | 起摆 + 平衡 | 关掉 | 经典小车倒立摆 |
| **C** | 起摆 + 抗大扰动 | 精细平衡 | 两个一起，最稳 |

程序烧录一次就存在主板里，之后**不用电脑**：用手把摆推到一边扶 1 秒就能换模式 / 启动；或者手机连机器自己开的 Wi-Fi 热点，在网页上切模式、调参数、看实时曲线。电子舱顶上的灯条用颜色和图案告诉你它在干什么（[使用说明](01_Docs/Operation_Guide.md)）。

机械部分按 MIE243 的工程设计流程自己设计（问题陈述 → Must/Should 规格 → 尺寸计算 → 加权矩阵比较概念 → 详细设计 → 验证计划）；[DengFOC 官方动量轮倒立摆](https://github.com/ToanTech/Inverted_Pendulum_DengFOC) 只作对照组。

> **状态（2026-12-15）：** 设计完成，整机真实模型全行程 × 整圈干涉检查通过，固件编译通过、控制核心主机闭环测试全过。打印件和外购件圣诞期间一起做，**还没在实物上测试**；飞轮电机扭矩、增益要上机再定。

![整机](02_CAD/整机/预览/整机_主视觉.png)

## 交付物在哪

| 要什么 | 看这里 |
|---|---|
| **打印**（全部 STL + 打印要求 + 材料用量） | [Christmas_Build_Kit.md](01_Docs/Christmas_Build_Kit.md) 第 3 节；电子舱另有一个 3MF |
| **买**（淘宝链接、参考价、数量） | [05_BOM/BOM_V3.md](05_BOM/BOM_V3.md)（由 `make_bom.py` 生成） |
| **采购清单（可打勾）** | [MOMENTUM 采购清单](https://claude.ai/artifact/A9dg1iQbpP8w55PsoZTeqq)（从 BOM_V3.csv 生成） |
| **爆炸图装配** | 5 步爆炸图 + 每步零件表：[Assembly_Exploded.md](01_Docs/Assembly_Exploded.md)；[3D 动画](https://claude.ai/artifact/Y8P5TRCZtRUAvokxv364Td)，视频 `02_CAD/整机/动画/MOMENTUM_三模式动画.mp4` |
| **设计审查** | 调试流程、USB、散热、重量清单：[Design_Review.md](01_Docs/Design_Review.md) |
| **方案比较** | 小车驱动 10 个方案加权打分：[Drive_Concept_Selection.md](01_Docs/Drive_Concept_Selection.md) |
| **装配** | 摆和轴承座：[Christmas_Build_Kit.md](01_Docs/Christmas_Build_Kit.md) 第 6 节；导轨：[Rail_Interface.md](01_Docs/Rail_Interface.md) 第 4 节；电子舱：[Electronics_Enclosure.md](01_Docs/Electronics_Enclosure.md) 第 5 节 |
| **接线** | [Wiring_Guide.md](01_Docs/Wiring_Guide.md)（接线总图、24 V 电源链、急停链、GX12 7 芯定义、上电顺序） |
| **怎么用** | [Operation_Guide.md](01_Docs/Operation_Guide.md)（手机网页、手势、灯条、演示循环、安全） |
| **保底版（不用打印）** | 全成品件 + 3 块激光切割金属板，只做固定底座起摆 + 平衡，电子件全复用：[Fallback_Minimal.md](01_Docs/Fallback_Minimal.md)（清单、DXF、装配、接线、固件设置） |
| **整机 3D 模型** | [02_CAD/整机/整机_总装.glb](02_CAD/整机/整机_总装.glb)（Windows 自带的 3D 查看器能直接打开）；干涉检查结果 [整机_干涉检查.md](02_CAD/整机/整机_干涉检查.md) |
| **造型规则** | [Design_Language.md](01_Docs/Design_Language.md) |

## 硬件

| 部分 | 选型 |
|---|---|
| 主控 / 驱动 | DengFOC V4（ESP32），M0 驱动飞轮，**24 V** 供电 |
| 飞轮电机 | 2208-80T 云台电机（KV100，7 对极） |
| 编码器 | 两个 AS5600（电机端 + 摆角端），各走一条 I²C |
| 转轴 | Ø8 h6 钢轴 + 两个 688ZZ，跨距 30 mm |
| 导轨 | 2040 × 700 底座 + MGN12 × 500 + MGN12H，G 字夹夹在桌沿 |
| 小车驱动 | 42 步进 + GT2 20 齿，TMC2209（独立模式，1/8 细分） |
| 急停 | 电子舱后面的灯环按钮：同时断飞轮和步进（PC817 使能链，插着 USB 也有效） |
| 结构件 | 普通 FDM 打印，全部一种材料：黑色 PETG（见 [FDM_Print_and_Cost.md](01_Docs/FDM_Print_and_Cost.md)）；金属只有飞轮的黄铜环 |

## 目录

```text
01_Docs/        设计文档（Redesign_Spec 主设计文档，其余见上表）
  calc/                   尺寸计算、小车仿真（Python）
02_CAD/
  整机/          整机总装（真实几何）、干涉扫描、渲染：build_full.py / render_full.py
  v4/            V4 外观件（CadQuery）：飞轮、摆臂、轴承座、端盖、G 字夹罩
  v3/            V3 零件（SolidWorks）+ 电子舱/（CadQuery）
  rail/          导轨小车打印件（CadQuery）：rail_v1.py + 第 2 轮外观件 rail_cosmetics.py
  v2/            上一版（飞轮已被 v4 替代；磁铁定心工装、推杆还在用）
04_Firmware/      PlatformIO 工程（ESP32 / Arduino）
  src/momentum_main.cpp   三模式固件（env momentum）
  lib/MomentumCore/       控制核心（纯 C++，主机测试 test/host/）
05_BOM/           采购清单 BOM_V3.md / .csv（淘宝链接，make_bom.py 生成）
```

## 编译固件

```bash
cd 04_Firmware
pio run -e momentum -t upload     # 三模式固件
# 控制核心的主机闭环测试（不用板子）：
g++ -std=c++17 -O2 -Ilib/MomentumCore/src test/host/test_core.cpp lib/MomentumCore/src/MomentumCore.cpp -o t && ./t
```

其他 env（`all_sensor_test`、`i2c_scan`、`balance_foc` 等）是单项测试程序。

## 致谢与第三方内容

- [SimpleFOC](https://github.com/simplefoc/Arduino-FOC) v2.3.3（MIT 许可）：放在 `04_Firmware/lib/Simple FOC/`，原许可文件保留在该目录里。
- [DengFOC 动量轮倒立摆](https://github.com/ToanTech/Inverted_Pendulum_DengFOC) 和 [DengFOC 驱动板](https://github.com/ToanTech/Deng-s-foc-controller)（灯哥开源）：固件结构和初始增益以它为起点；官方模型只作对照，没有放进本仓库。
- [SimpleFOC 动量轮倒立摆](https://github.com/simplefoc/Arduino-FOC-reaction-wheel-inverted-pendulum)：DengFOC 版的原始项目。

分工说明：机械设计、装配、焊接和测试是我做的；固件代码和计算脚本由 AI 助手（Codex、Claude）编写。
