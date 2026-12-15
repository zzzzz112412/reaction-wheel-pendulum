# 一维动量轮倒立摆 · Reaction-Wheel Inverted Pendulum

个人项目：单轴动量轮（反作用轮）倒立摆，目标是从自然下垂起摆，到顶端平衡住。
机械部分按 MIE243 的工程设计流程自己设计（问题陈述 → Must/Should 规格 → 尺寸计算 → 加权矩阵比较概念 → 详细设计 → 验证计划）；[DengFOC 官方动量轮倒立摆](https://github.com/ToanTech/Inverted_Pendulum_DengFOC) 只作对照组。

> **状态：** 设计阶段（V3）。CAD 和 STL 已出，打印件和新固件都还没做，也还没测试。

![V3 剖视图](01_Docs/assets/面试_剖视图/V3_剖视.png)

## 硬件

| 部分 | 选型 |
|---|---|
| 主控 / 驱动 | DengFOC V4（ESP32），只用 M0 通道，12 V 供电 |
| 电机 | 2208-80T 云台电机（KV100，7 对极） |
| 编码器 | 两个 AS5600（电机端 + 摆角端），各走一条 I²C |
| 转轴 | Ø8 h6 钢轴 + 两个 688ZZ，跨距 30 mm |
| 底座 | 2020 铝型材 + 两个 G 字夹夹在桌沿 |
| 结构件 | SLA 光敏树脂打印，实心 |

## 目录

```text
01_Docs/        设计文档
  Redesign_Spec.md        主设计文档：规格、尺寸计算、概念比较、验证计划、决定表
  Christmas_Build_Kit.md  测量清单、打印清单、采购清单、装配步骤
  Wiring_Guide.md         V3 接线方案：接线总图、电源链路、引脚表、上电顺序
  Project_State.md        暑假版的接线、固件命令和测试记录
  calc/                   尺寸计算和起摆仿真脚本（Python）
  assets/                 概念图、剖视图
02_CAD/
  v3/             当前版本：SolidWorks 零件和装配、STL/、api_scripts/（改尺寸后重跑的 C# 脚本）
  v2/             上一版（只有飞轮、磁铁定心工装、推杆还在用）
  根目录          暑假原版
04_Firmware/      PlatformIO 工程（ESP32 / Arduino），各个测试程序是不同的 env
05_BOM/           V3 采购清单 BOM_V3.md / .csv（带淘宝链接，make_bom.py 生成）
```

## 编译固件

```powershell
cd 04_Firmware
pio run -e balance_foc -t upload
```

`platformio.ini` 里每个 env 对应 `src/` 里的一个程序（`balance_foc`、`all_sensor_test`、`i2c_scan` 等）。

## 致谢与第三方内容

- [SimpleFOC](https://github.com/simplefoc/Arduino-FOC) v2.3.3（MIT 许可）：放在 `04_Firmware/lib/Simple FOC/`，原许可文件保留在该目录里。
- [DengFOC 动量轮倒立摆](https://github.com/ToanTech/Inverted_Pendulum_DengFOC) 和 [DengFOC 驱动板](https://github.com/ToanTech/Deng-s-foc-controller)（灯哥开源）：固件结构和初始增益以它为起点；官方模型只作对照，没有放进本仓库。
- [SimpleFOC 动量轮倒立摆](https://github.com/simplefoc/Arduino-FOC-reaction-wheel-inverted-pendulum)：DengFOC 版的原始项目。

分工说明：机械设计、装配、焊接和测试是我做的；固件代码和计算脚本由 AI 助手（Codex、Claude）编写。
