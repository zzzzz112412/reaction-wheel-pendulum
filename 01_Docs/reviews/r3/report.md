# 三模式导轨飞轮倒立摆 第三轮独立工程复核

> **整套送印、整单采购、带动力回零和起摆均暂缓。** 先改缓冲座、压板、转接板与锁块，修复故障叠加后的自动重启路径。五项放行条件均未完全满足。可并行推进不受改版影响的通用件和铜环询价。

评审对象为 [main · c87a7cc98281f8d9278d3e4e079f55ef081b967d](https://github.com/zzzzz112412/reaction-wheel-pendulum/tree/c87a7cc98281f8d9278d3e4e079f55ef081b967d)，对照 08f8541 与 [整改表 42-65](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/External_Review_2026-12-19.md#L42-L65)。本报告仅针对该提交。文中的源文件链接均指向评审基线。

## ① 第二轮九项与第一轮遗留

每行按原问题的范围判定。已修复的局部尺寸单独列明，新增问题按第③节的编号查证。“没改好”也包含缺少决定性证据的情形。行号均指本次提交。

| 原编号 | 结论 | 复核结果及定位 |
| --- | --- | --- |
| P0-01 许可 | 改出新问题 | IO15 与 IO4 已分开，RAIL 0 仍查 IO4，RAIL / SIGNX 作废回零，输入未恢复不能 CLEAR。已有跌倒故障时再失许可，自动重试仍可能生效。forceStop 不清空队列。见 01、02。 |
| P0-02 凸轮 | 已改好 | 原三处几何错误已修。滚轮横向 9.75，X 为 +24.65 / −110.65。实测网格斜率 0.57735，外耳避开滚轮。名义触发点可复现。最坏工况另见 03。 |
| P0-03 开关 | 没改好 | SS-01GL2 金触点、M2.3 和限挠台已落实。最坏组合仍可能不动作，PC817 最小 CTR 的测试条件用错。见 03、05。 |
| P0-04 命令 | 改出新问题 | JOGGING 和 PULSE 独立，回中查拒绝和计数，STOP 通常解除循环。旧命令、自动 INIT、B 模式脉冲和 HOME 仍有失效路径。见 01、02、06。 |
| P0-05 传动 | 改出新问题 | 驱动座耳孔及 40 mm 通道已通。压板孔心已对齐，拖链耳挡住四条直线工具路径，螺钉端部还会伸到型材内。见 04。 |
| P1-06 检查 | 没改好 | 导轨覆盖 97 个位置。整机细扫到 ±159.9，只有静态使用体积表。漏建紧固件、NaN 和缺失上限放行，报告没有调用导轨检查。见 08。 |
| P1-07 控制 | 没改好 | 含滤波的固定延时稳定性基本复现，A 的 25° / 0.30 已统一。停车预测仍只取最后一拍，0.7 可被持久参数突破，Ø100 无法按说明切换。见 07、09。 |
| P1-08 文档 | 没改好 | 首版灯条已撤，双光耦限位与反馈测试有实质改进。接线图漏 P5B，首次断电后的圈数确认、二次触发、打印清单仍有矛盾。见 10、⑤。 |
| P1-09 轮毂与轴承 | 没改好 | M2、M3 标称叠厚已对，裸拧试深已取消。压筋确有实物几何。转子安全深度、压配上下限与预紧仍缺免调整验收依据。见 11。 |

### 第一轮 14 项追溯

| 原项 | 结论 | 剩余边界 |
| --- | --- | --- |
| 1 急停 | 改出新问题 | 正常双路区分已成立。复合故障未锁住，见 01。 |
| 2 回零与点动 | 改出新问题 | 点动主状态已修。方向误判和回零二次触发缺失，见 02。 |
| 3 停车 | 没改好 | 已显式应用刹车加速度。队列、时序与实际减速仍待证。 |
| 4 端部与绕线 | 改出新问题 | 有缓冲器选型和原始角计圈。安装、失计数、断电惯性和防护仍开放。 |
| 5 手势与参数 | 没改好 | 普通故障不能手势清除，已有范围和交叉检查。跌倒叠加故障及旧速度参数仍可穿过。 |
| 6 F 夹 | 没改好 | 垫块一体、宽 24、右端 X293 已修。M5 有效啮合和 M10 垫高后后脚悬空风险见 11。 |
| 7 步进安装 | 已改好 | 独立 3 mm 板，四孔均通，另有三个塔孔和 Ø12 让轴。[塔与板 196-233](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L196-L233)。采购时仍要锁定带轮轴向尺寸。 |
| 8 紧固件 | 改出新问题 | MGN 和拖链局部厚度已修。新压板、缓冲座、锁块装配冲突见 04、11。 |
| 9 铜环 DXF | 已改好 | 三份均为 8 个 XY 圆，Z 为 0，6 个等距孔。详见下表。 |
| 10 铜环外唇 | 已改好 | 已恢复外唇，Ø100 改为 M3。[飞轮轮缘 147-177](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/flywheel_v4.py#L147-L177)。仍需由打印厂确认桥接质量和动平衡。 |
| 11 轴承 | 没改好 | 已去掉挑档要求。现有装配指南仍按手感调轴环，不符合免调整要求。 |
| 12 SVPWM | 已改好 | 24 V / √3 ≈ 13.86 V，12 V 指令有名义余量。关断仍调用 move 刷新速度。[配置 762-774](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L762-L774)、[速度更新 405-412](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/Simple%20FOC/src/BLDCMotor.cpp#L405-L412)。 |
| 13 延时增益 | 已改好 | 限定于 Ø85 默认增益和给定线性固定延时模型。实测延迟仍须验证。 |
| 14 供电 | 没改好 | 灯条已移除。母线、拖链上游和支路保护见⑤。 |

## ② 放行条件逐条判断

| 条件 | 结论 | 拒绝放行的直接依据 | 复验要求 |
| --- | --- | --- | --- |
| 急停与寻零分开，恢复无动作 | 不满足 | 两路逻辑区分成立。许可丢失叠加可重试故障，恢复后实测核心重启。 | 任意阶段撤许可，恢复及 CLEAR 后保持禁能，只有新启动才允许动作。 |
| 点动能到位且能停 | 不满足 | 正常 JOG 已有到位判断。未验证硬件队列、停后抢占和实位移。A 模式点动晚拍仍保留回零。 | 正反点动、中途 STOP、许可丢失、堵转和断续通讯逐一注入，核对 STEP 脉冲与真实位移。 |
| ±160 全程含滚轮及工具 | 不满足 | 工具被拖链耳挡，锁块与撞击钉干涉。整机扫描未包含真实压缩过程和全部紧固件。 | 按装配阶段验工具路径，按运行阶段验两端闭区间及容差极限，分开检查 Ø85 和 Ø100。 |
| 紧固件叠厚、旋入量及路径 | 不满足 | 底座 M5 头与缓冲器冲突，压板孔偏、螺母槽破边，M5 进槽量与啮合量混算。 | 逐颗给出头型、螺纹有效深度、突出量、极限余隙及装入顺序。 |
| 电气额定和支路保护 | 不满足 | P5B 料号和位置有误，27 V 缺 V4 依据，4 A 适配器与保险不一定配合。 | 确定电源与整板边界，先实现支路保护，负载侧记录故障波形和温升。 |

### 可单独推进的采购

**可先询价或分单**　不受改版影响的工具、合规线材、已定型号的 SS-01GL2 和 688ZZ 可以先备。下表是本提交文件的实际圆心与半径复核，尺寸单位 mm。只要保留当前飞轮接口，Ø85 与 Ø100 可按新版图下切割单，要求去毛刺、孔位和同心度验收。Ø120 维持可选。

| 本版图纸 | 外径 / 内径 | 孔数 × 孔径 / 分度圆直径 | 最窄铜边 | 处理 |
| --- | --- | --- | --- | --- |
| [Ø85](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/DXF/%E9%A3%9E%E8%BD%AE_v4_D85_%E9%87%91%E5%B1%9E%E7%8E%AF_%E6%BF%80%E5%85%89%E5%88%87%E5%89%B2.dxf) | 82.8 / 70.8 | 6 × 3.4 / 77.2 | 1.10 | 默认，两片 |
| [Ø100](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/DXF/%E9%A3%9E%E8%BD%AE_v4_D100_%E9%87%91%E5%B1%9E%E7%8E%AF_%E6%BF%80%E5%85%89%E5%88%87%E5%89%B2.dxf) | 97.5 / 83.4 | 6 × 3.4 / 91.6 | 1.25 | 备用，一片 |
| [Ø120](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/DXF/%E9%A3%9E%E8%BD%AE_v4_%E9%87%91%E5%B1%9E%E7%8E%AF_%E6%BF%80%E5%85%89%E5%88%87%E5%89%B2.dxf) | 117 / 100 | 6 × 4.4 / 110 | 1.30 | 不列必买 |

**暂缓**　RB0806 两只约 ¥240，先锁定缓冲座新剖面及供应图。压板、转接板、锁块、限位支架、缓冲座、垫块和外壳留到下一版。电源、P3、保险、GX12、斩波与线束随最终电气图统一采购。按 [BOM](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/05_BOM/BOM_V3.md) 的“买”行数量乘单价约 ¥1,061，加打印 ¥50–170 约 ¥1,111–1,231，未计新增保护、防护及运费。[成本页 82-95](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/FDM_Print_and_Cost.md#L82-L95) 的旧总额不能用作本版预算。

## ③ 新问题与复现方法

P0 会阻止对应的加工或带动力测试。P1 应在冻结整机前完成。所有尺寸为名义 mm。标成“模型”的结果取决于所列假设，未推断真实机器一定照此运动。

### P0 · 01　先跌倒再失许可，恢复后能自行起摆

[首次故障 55-68](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.cpp#L55-L68)　·　[监管 312-335](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.cpp#L312-L335)　·　[自动链 486-533](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.cpp#L486-L533)　·　[主循环 815-851](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L815-L851)　·　[FastAccelStepper 2.0.2 第 440–456 行](https://github.com/gin66/FastAccelStepper/blob/2.0.2/src/FastAccelStepper.h#L440-L456)

**原版核心复现。** 模式 A、演示循环已武装，先进入 BALANCE 再跌倒，随即将 plusOk 拉低 200 ms，在 1 s 等待结束前恢复，摆回下垂。故障仍记为 `fell over`，丢许可时 `permitLost=1, armed=1`。不再发 GO，约 2.2 s 后观察到 **SWINGUP**。前提是控制器持续供电，例如接 USB。这里复现的是状态机发出启动意图，电机是否动作还取决于现场供电。

原因是 FAULT 中的新危险不覆盖首因，主循环也只在首次进入 FAULT 时处理 cartDrop 与 disarm。另一方面，库的 `forceStop()` 会继续发完已入队的命令。即便第一次故障正好是急停，也不能用这个调用证明恢复时已无旧脉冲。

**修改**　首因只做日志，另设不可重试的许可丢失锁存。无论当前状态，每次撤许可都撤销自动链、作废 HOME、硬件禁止执行，使旧脉冲在禁能期间失效。采用经驱动版本验证的中止流程，丢弃位置，等待队列和硬件输出均静止，再由人工复位。CLEAR 只回无动作状态。增加“先跌倒再断许可”、单独 −X、USB 供电、掉电再上电及复位按钮长按测试。

### P0 · 02　回零方向可误判，寻零并没有第二次慢速触发

[回零 373-434](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.cpp#L373-L434)　·　[阈值 200-205](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.h#L200-L205)　·　[驱动适配 321-380](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L321-L380)　·　[台架初态 423-501](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/test/host/test_core.cpp#L423-L501)　·　[说明 68-71](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Operation_Guide.md#L68-L71)

**模型与 C++ 双重复现。** 维持原测试的 Ø85 惯量、摩擦模型与角度量化。方向接反，实际向 +X 走 4 mm，0.1 m/s、3 m/s²，2 ms 采样。最低点偏角取 θ−π，初速为 0。只改变初始偏角，控制器的判定就变了。

| 初始偏角 | 200 ms 内 Δθ 最小 / 最大 | 原版 Homing 结果 |
| --- | --- | --- |
| 0° | 0 / +1.670° | 拒绝，正确 |
| +3° | −3.428° / +1.230° | 进入 SEEK，误判 |
| +4° | −4.746° / +1.055° | 进入 SEEK，误判 |

摆在小幅振荡的转折点也有零角速度。自然回摆能盖过方向激励。`start()` 没要求有效 ZERO、接近最低点或持续静止。直接套用 5° 的 hangingStill 仍会放过 3°。建议要求已校零、线已确认、连续稳定并检查残余摆幅，改用双向短激励与预期响应的相关性，最好用独立小车方向反馈。未判明则停，禁止继续长距离 SEEK。

DIR_TEST 的 running 始终为真时，20 s 后仍 busy。HOMING 未受 8 ms 晚拍保护，`runBackward / runForward` 返回值被忽略。SEEK 第一次 −X 断开就把位置写成 −150，随后往 +X 退到闭合，停车直回中。短暂断线再恢复可能被当作有效触发和释放。0.1 mm 检查只能说明步数到位。30 mm/s 找 15 s 约 450 mm，超过整轨有效跨度。

**修改**　每段加实际时间、位移上界、返回码及进度检查。首触后退出到稳定闭合，再低速同向复触，核对两次边沿距离和释放量。触发位置由固定基准限定。对持续常闭、断续开路、错误方向、脉冲被拒绝分别注入故障。输入无法区分的故障须靠独立终端保护兜底。

### P0 · 03　平台最坏压量不足，动作窗口可能没有右端点

[弹片与平台 396-451](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L396-L451)　·　[支架 454-476](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L454-L476)　·　[凸轮 STL](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/STL/%E9%99%90%E4%BD%8D%E5%87%B8%E8%BD%AE_%2BX_v1.stl)　·　[支架 STL](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/STL/%E5%BC%80%E5%85%B3%E6%94%AF%E6%9E%B6_%2BX_v1.stl)　·　[欧姆龙 SS 图表](https://components.omron.com/sites/components.omron.com.eu/files/datasheet_pdf/B032-E1.pdf#page=6)

从 +X 凸轮 STL 取 Z=−23 截面，X=162、172 的上沿 Y 分别为 −78.6303、−72.8568。平台 Y=−69.9。旧斜率问题已排除。按代码假设，OP=14.5、动作力 0.49 N、k=0.9 N/mm，弹片退让约 0.544，名义动作点 150.00。

> **最坏组合下，平台仍差 0.044 mm。** 触发条件要求滚轮下沿相对安装孔距离 ≤13.700。现有模型给出 12.900 + 0.300 + 0.490 / 0.900 = 13.744。平台后已不再加压，所以无法把它四舍五入成 13.7 并保证触发。这里证明的是保证失效，不能据此断言每只开关都失效。

只考虑这些量，平台名义值最多 12.856 且尚无余量。另一端 OP=15.3、OT 仅保证 1.2，若平台实值 12.6，至少要让出 1.5 才能避开超过保证行程。限挠台 2.2 只限制最大变形，无法保证先让出 1.5。动作力上限也不能当固定值来算最早点。根部实际是三角加强，支架转角与滚轮摆弧均会改变接触位置。

**修改**　以安装孔、导轨和型材端面建立公差链，两侧用端面定距件固定凸轮和墙。用“刚性定位开关 + 可让位触发件”或已给出力位移上下界的标准件，限定滚轮最大压入量。以最早、最迟、释放和平台剩余行程四项验收。当前凸轮键只约束槽横向，在长槽内仍可沿 X 滑动，给一组坐标不能保证免调。

### P0 · 04　缓冲座、皮带夹和锁块有可复现的装配冲突

[夹座 80-94](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L80-L94)　·　[螺母与拖链 157-175](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L157-L175)　·　[压板和缓冲座 318-379](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L318-L379)　·　[锁块 530-540](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L530-L540)　·　[Bossard ISO 4762](https://media.distrelec.com/Web/Downloads/_t/ds/1003763_eng_tds.pdf#page=1)

以下按 ISO 4762 常规头型计算，R15 未限定其他头型。单位 mm。

**缓冲座。**[正端](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/STL/%E7%BC%93%E5%86%B2%E5%BA%A7_%2BX_v1.stl) 的 X 孔心 184、192，[负端](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/STL/%E7%BC%93%E5%86%B2%E5%BA%A7_-X_v1.stl) 为 −220、−228，间距均为 8。两颗常规 M5 圆柱头先互撞。头顶 Y=−55.4+5=−50.4，中心 Z=−62，和轴线 Y=−48.5、Z=−67.5 的缓冲器也冲突。以第一孔的中心 X 截面计，头部占据的 YZ 区到缓冲器轴线最近约 √(1.9²+1.25²)=2.27，小于 M8 半径 4。先装螺钉也无法消除此重叠。R15 另选头型需重新验算。应改为偏离缓冲器投影的宽底座或侧耳，按螺钉头、两枚实际 T 螺母长度和工具外径一起定间距。

**皮带夹。**[压板](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/STL/%E7%9A%AE%E5%B8%A6%E5%8E%8B%E6%9D%BF_x2_v1.stl) 局部孔心 3、9.25，第二块平移 −17.75 后为 −14.75、−8.50。[转接板](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/STL/%E5%B0%8F%E8%BD%A6%E8%BD%AC%E6%8E%A5%E6%9D%BF_v2.stl) 截面孔边分别是 −16.45…−13.05、−10.20…−6.80，中点完全一致。压板孔位无需平移。

在 Y=−64.5 沿 +Z 探测 X=−27、−20.75、−14.75、−8.50，四条射线都穿过 Z=−115…−101 内的拖链耳。压板背面在 −83.8，轴向空间仅 17.2，扣除 3 mm 头高约 14.2。直工具不可达。最后一槽 X=−8.5±2.85，切至 −5.65，超过夹座边 −6 达 0.35，邻槽间最薄仅 0.30。M3×12 端部到 Z=−71.8，名义进入 2040 后面包络 0.2，实际是否碰铝取决于型材截面与牙端倒角。改为可拆拖链耳或从另一个方向锁紧，增加夹座宽度、封闭螺母槽，按实物头型重新选长度，验证带背及齿形受压后仍有间隙。

**锁块。**[STL](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/STL/%E5%B0%8F%E8%BD%A6%E9%94%81%E5%9D%97_v1.stl) 在撞击轴线 Y=−48.5、Z=−67.5 留 X=−30.2…−5.8 的开口。含圆头后的后伸臂从 −31.65 到 −4.35，左右各侵入 1.45。先加避让窝或换成侧插定位销。两端 M3×6 撞击钉底孔也恰好深 6，没有留攻丝引牙和孔底余量。不要靠拧不到底来获得伸出量。

### P0 · 05　限制行程的电路与断电路径仍需独立验证

[按钮 80-92](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Wiring_Guide.md#L80-L92)　·　[限位 225-247](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Wiring_Guide.md#L225-L247)　·　[去抖 222-227](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L222-L227)　·　[Sharp PC817](https://global.sharp/products/device/lineup/data/pdf/datasheet/PC817XxNSZ1B_e.pdf#page=1)

PC817 的 50% 下限对应 IF=5 mA、VCE=5 V、25 °C。限位输入约 2.28 mA，EN 链 4.7 kΩ 也只有约 4.85 mA。IO 端目标是可靠饱和低电平，另有 ESP32 内上拉，不能直接套用该下限。选择有低电流和全温保证的具体分档，或重算限流、低电平、功耗、温度和老化余量。100 nF × 10 kΩ 名义时间常数 1 ms，再叠加两次采样，测最坏响应。回路共地，不能按独立隔离供电评估。

P3 的 NO 同时喂 V4 输入、7 脚 EN 回送和 +X 光耦。断开后电容与潜在回馈仍可能维持节点电压，延时未测。单独按 +X 只切 IO4 回路，7 脚仍有电，不能把 IO4 高一概当作功率级已关闭。单独断 7 脚也可能使驱动失能、IO4 正常、计步继续。复位后 EN 由电源直接拉回，缺少独立再启动许可。把停机按钮固定在静止端、触点与储能节点解耦，反馈实际禁能状态，验证任何一路断线均锁停。移动舱上的自锁电源按钮不能作为唯一可够到的急停。

### P0 · 06　STOP 后旧命令、B 模式脉冲和绕线判定仍有缺口

[命令入口 443-528](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L443-L528)　·　[队列和手势 673-739](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L673-L739)　·　[STOP 146-188](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_web.cpp#L146-L188)　·　[计圈与监管 294-335](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.cpp#L294-L335)　·　[对齐 234-298](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/Simple%20FOC/src/BLDCMotor.cpp#L234-L298)

**旧命令。** 主循环先 takeStop 再 readSerial，后者排空队列。若其中已有 GO 或 HOME，可能同一轮再次武装。网页重试五次无单次超时，HTTP 成功只表示置位。加停止代号和锁存，清理旧动作，等待控制周期确认停稳，拒收旧代号。手动 HOME、GO 需和自动入口共用准入函数。OTA 许可还需排除启动等待期、保证与动作互斥。

**脉冲。** B 模式允许 PULSE，实际会驱动飞轮，但飞轮反馈与超速监管按 mode != B 判断。核心复现 wheelOk=false 后仍输出 wheelEnable=1。应按实际执行器启用状态监管。未确认圈数时 PULSE 请求可接受，下一拍即故障。手动 INIT 在缺零位或摆角无效时绕过悬垂检查，自动 INIT 也不走 still。对齐包含阻塞延时，期间普通 STOP 不能及时服务。未经确认别自动执行有力矩的对齐。速度无效应判为未知。

**计圈。** 原始角跟踪避免了 ZERO 幻圈。但未 ZERO 时，即使角速度 2 rad/s，confirmUnwound 也返回真。相邻有效样本相隔 500 ms，仍显示已知。丢失逻辑只累加 pivotOk 为假的周期。要求有效零点、连续下垂静止、明确人工确认，按有效采样时间戳判失联。起摆及 PULSE 的计时是按名义 2 ms 累加，若每拍 6 ms，15 s 限制可拖至约 45 s，未触发 8 ms 晚拍。改用单调时钟截止时间。A 模式点动 12 ms 晚拍故障也实测保留 homed，应按小车参与情况作废。

### P0 · 07　0.7 m/s 只是默认值，预测没有还原实际步进队列

[参数和持久化 98-156](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L98-L156)　·　[停车预测 334-368](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.cpp#L334-L368)　·　[停车和驱动 255-284](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L255-L284)　·　[库版本 63-72](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/platformio.ini#L63-L72)　·　[仿真 220-235](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/calc/cart_sim.py#L220-L235)

SET cartSpeed 和 flash 仍接受 1.0 m/s，旧参数可覆盖新默认值。同质量动能变为约 2.04 倍。速度 0.7、匀速延时 10 ms、减速度 15 时要 23.33 mm，1.0 时要 43.33 mm。把安全上限、开机迁移和仿真输入统一。软件比较实际在 |x| > 142 mm 触发，JOG 目标才裁到 140。

取 X=128 mm、v=0.55 m/s、排队 5 拍，每拍 2 ms。最后命令 −15，假定五拍全为 −15 得停车 138.08 mm。若前四拍 +15、末拍 −15，积分后再以 15 刹车得到 147.84 mm。这个局部反例说明只看末拍不足以给出上界，尚未证明它能从完整控制序列到达。JOGGING 又把 lastAccel 清零，A 模式的 cartHold 会发加速度却不进入 cartActive。

按实际排队轨迹或每方向最坏可达包络计算，计入下一次采样、脉冲管线、速度估计误差、丢步和实测最低减速度。固定加速到限速后分段积分。[代码注释 43-51](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L43-L51) 的 RMT 1 ms 不能直接移植到 IDF4。[库说明](https://github.com/gin66/FastAccelStepper/blob/2.0.2/src/FastAccelStepper.h#L538-L550)把 IDF4 的双半区播放时间和 IDF5/6 的 1 ms 分开描述。断电滑行须另算。

### P1 · 08　“零干涉”报告存在漏检路径

[构件 78-120](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/%E6%95%B4%E6%9C%BA/build_full.py#L78-L120)　·　[运动 168-202](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/%E6%95%B4%E6%9C%BA/build_full.py#L168-L202)　·　[静态 240-278](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/%E6%95%B4%E6%9C%BA/build_full.py#L240-L278)　·　[上限表](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/%E6%95%B4%E6%9C%BA/overlap_limits.json)　·　[导轨检查 626-700](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L626-L700)　·　[已提交报告 3-16](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/%E6%95%B4%E6%9C%BA/%E6%95%B4%E6%9C%BA_%E5%B9%B2%E6%B6%89%E6%A3%80%E6%9F%A5.md#L3-L16)

导轨扫掠包含 ±160，整机止于 ±159.9、摆角每 10°，tool 只进静态，MATED 配对运动时仍跳过。整机使用自由滚轮、固定压到平墙的顶杆。缺运行皮带、移动拖链完整弯曲段、开关焊片引线、锁块及多组螺钉。0.5 mm 的负端螺母间隙也没有制造余量保证。

导轨模型第 373–376 行令 body0 随 tip 平移，压缩时整个本体后退。第 653 行先把 stroke 限在 5.8 以内，661 行又跳过撞击对，后面没有独立检查规则③。[SMC RB 型录](https://www.smcworld.com/catalog/en/actuator/RB-E/6-2-3-p0895-0917-rb_en/data/6-2-3-p0895-0917-rb_en.pdf#page=7) 第 7 页给的是 D=2.8、H=6、F=2.4、L=33.4、S=40.8、LL=46.8。LL−L=13.4 含前、后非螺纹部分，外露杆段为 6。尖端突出 4.15 时，筒体前端在墙内 1.85，螺纹约从 4.25 到 37.65，末端到 42.65。保持外壳、螺母不动，只缩杆。定位规应对准杆端，[表格 81-82](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Rail_Interface.md#L81-L82) 写的本体端面与源代码不同。

求交抛异常已记录，但返回 NaN 时大小比较均为假。上限表缺键或读取异常返回空字典时 `lim is None` 直接通过。[报告 305-315](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/%E6%95%B4%E6%9C%BA/build_full.py#L305-L315) 把导轨检查 0 处写成常量，[脚本入口 729-731](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L729-L731) 没按 check 返回值退出。应强制检查有限值、完整键集合、局部允许区域和非零退出，生成同一次构建的结果。至少注入一组缺表、NaN、故意增厚螺钉的失败测试。

### P1 · 09　固定延时线性稳定，B 起摆在长延时下触发保护

[增益 56-67](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.h#L56-L67)　·　[公开参数 23-50](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/calc/flywheel_small_results.md#L23-L50)　·　[延时 95-141](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/calc/cart_sim.py#L95-L141)　·　[A 参数 25-29](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/calc/swingup_sim.py#L25-L29)　·　[参数表 55-60](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_web.cpp#L55-L60)　·　[换轮 114](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Operation_Guide.md#L114)

独立构造 2 ms 离散系统，含差分滤波 0.30、C 轮速滤波 10 ms，按每 2 ms 一个固定延时扫描。下表给出谱半径。右两列为另跑仓库 cart_sim 的非线性起摆，使用相同显示增益，保留原脚本内置的 10 ms 停车预测，单独改变实际指令延时。

| 尺寸 / 模式 | 0–24 ms 最坏 | 30 ms | 10 ms 起摆 / 最大行程 | 20 / 24 ms 起摆 |
| --- | --- | --- | --- | --- |
| Ø85 B 固件 | 0.989654 | 0.998092 | 1.962 s / 83.2 mm | 均因停车预测退出 |
| Ø85 C 固件 | 0.978746 | 0.989230 | 1.962 s / 82.4 mm | 均通过 |
| Ø100 B 表值 | 0.989470 | 0.997178 | 1.980 s / 83.1 mm | 均因停车预测退出 |
| Ø100 C 表值 | 0.978632 | 0.989598 | 1.980 s / 83.1 mm | 均通过 |

Ø85 B 若用报告中一位小数的系数，最坏为 0.989992。Ø100 B 公布的 0.9885 未按显示值复现，可能有舍入差异，建议输出优化器全精度和固件回读值。20 / 24 ms 下 B 的失败是保护触发，不能解读为特征值越界。原主机测试默认步进延时 3 拍即 6 ms，B 最大 98 mm。[12 / 20 ms 个案 274-293](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/test/host/test_core.cpp#L274-L293)没有覆盖整个起摆区间。脚本在开关处返回，不计算滑行到 ±160 和撞击。真实 Wi-Fi 抖动、扭矩、负载和摩擦均未验证。

Ø100 说明要求经网页 SET 写 kB、kC、mgl、jp。固件 [tunables 98-109](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/src/momentum_main.cpp#L98-L109) 与网页均无这些键。采用编译期或原子切换的整套轮型配置，保存版本和校验值，切换前停稳，切换后作废旧标定和不兼容的 NVS。仅修改 kA 会留下混用参数。

### P1 · 10　分段调试说明会漏件，也会在重启后卡住

[打印单 106-118](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Christmas_Build_Kit.md#L106-L118)　·　[打印单 29-31](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/FDM_Print_and_Cost.md#L29-L31)　·　[分解装配 34-52](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Assembly_Exploded.md#L34-L52)　·　[调试 145-155](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Rail_Interface.md#L145-L155)　·　[电源表 69-86](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Wiring_Guide.md#L69-L86)　·　[总图 146-166](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/assets/wiring_v3.svg#L146-L166)

整包打印表缺皮带压板 ×2、惰轮隔套 ×2、缓冲器定位规 ×1，仍写橡胶缓冲柱。R15B 又说用平垫调惰轮。SVG 与接线表没把 P5B 串入两分支。Rail 第 139 行仍写 ±150 停车，第 152 行称慢速复触。统一用一张带版本号的装配、打印、接线清单，不把旧方案混入执行步骤。

反馈测试会锁 FAULT。恢复输入后须确认状态和 CLEAR。UNWOUND 放在断电接电机之前，若 MCU 也重启，下一步 PULSE 会因圈数未知跳闸。每次重启都应重新确认。手不得放在运动小车的按钮旁随车操作。装配、解缠先断开能源并确认停稳，调试使用固定、可及的停机装置与防护。保护未就绪前不要用故意摔摆验证耐压。

### P1 · 11　紧固件与免调整条件还差哪些尺寸

[转接板 139-179](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L139-L179)　·　[惰轮 291-315](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_v1.py#L291-L315)　·　[垫块 173-191](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/rail/rail_cosmetics.py#L173-L191)　·　[安装 98-106](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Rail_Interface.md#L98-L106)　·　[M9 / M10 68-69](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/05_BOM/BOM_V3.md#L68-L69)　·　[轴环与电机 215-227](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Christmas_Build_Kit.md#L215-L227)

| 部位 | 实际尺寸链和处置 |
| --- | --- |
| F 夹和桌面 | 118+20+18=156，另有 2–3 mm M10 与钳口垫。用 200 开口、喉深 50–70 的 F 夹。模型后脚、驱动座和惰轮座均按直接落桌，若只垫型材，其他脚会悬空。改共面无胶防滑垫覆盖全部支点，锁定厚度及压缩量。 |
| 型材槽 | 压件 6.6 配 M5×12 进槽 5.4。若螺纹始于槽唇下 2，则啮合约 3.4。F 夹头下 6 配 ×10 仅进槽 4，按同样槽唇只啮合 2，低于项目自定 3。转接板侧耳 4 配 ×10 进槽 6，在最小槽深 6 时无底隙。按实际螺母凸台和型材图选长度。 |
| 导轨和拖链 | MGN12H 的 M3×6 进 3，距假定底深 3.5 留 0.5。移动端厚 6，加端头 4、垫圈 0.5、假定螺母 2.4，共 12.9，×14 露 1.1。须将端头厚度、孔距、拖链弯径及电缆最小动态半径写进 R9/R10。 |
| 惰轮 | 叉口实测 14.2，两个宽 5 的轴承和两个厚 2 的隔套合计 14。M5×35 从 −46 到 −81，按螺母厚 5 露 1。删除额外平垫，检查压合 0.2 后隔套只压内圈。长槽中心距叉侧仅 6，若朝叉偏 5，剩 1 放不下常规 M5 头，不能承诺双向完整 ±5。 |
| 飞轮与定子 | [Ø85](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/STL/%E9%A3%9E%E8%BD%AE_v4_D85.STL) 和 [Ø100](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/STL/%E9%A3%9E%E8%BD%AE_v4_D100.STL) 在 X=7.7、Y=0.1 的 Z 截面为 −2…0.75，头下厚 2.75，M2×6 进 3.25。[摆臂](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/STL/%E6%91%86%E8%87%82_v4.STL) 电机端厚 7，加板 1.6，M3×12 进 3.4。相同厂家装法支持名义值，未取得此批电机最小安全孔深、板厚和凸台公差。下单锁图，不靠裸拧或到场加垫。 |
| 轴承与预紧 | [压筋座](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/STL/%E8%BD%B4%E6%89%BF%E5%BA%A7_v4_%E5%8E%8B%E7%AD%8B.STL) 在 Z=−3.3、−32 都量得筋顶 ±7.9，孔壁约 ±8.3。直径过盈 0.2 即单边 0.1。[筋形 63-80](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/02_CAD/v4/v3_port.py#L63-L80) 不给打印尺寸散布、长期松弛或预紧力。装配包仍要求塞尺和移动轴环。让供应方按两孔同轴、压入力、保持力、起动阻力矩验收，波垫采用有额定曲线的定长限位套。 |

## ④ 设计建议与两项取舍

保留黑色 PETG、0.4 喷嘴、单批打印、118 mm 桌边无胶夹装及 24 V / 4 A 电源。以下工作量是设计与台架验证的人日估计，未包含物流。优先把尺寸、插头与保护接口在发货前冻结，验收失败由供应方在发货前处理。

| 建议 | 收益 | 代价 | 工作量 |
| --- | --- | --- | --- |
| 保留车载双开关，端面基准定位两凸轮与挡墙 | 维持 7 芯与 GX12，避免靠目测放置 4 个槽内件 | 增加定长定位件，验证弹片和引线对动作力的影响 | 1–2 人日 |
| 加独立固定停机与再启动许可 | 急停可及，掉电恢复不会直接驱动，能监督 EN 实际状态 | 增加固定盒、互锁器件和反馈。需与完整电气图共同定型 | 2–4 人日 |
| 缓冲座外移螺钉，带夹与拖链耳分体 | 消除硬干涉，工具能直进，维护不拆整车 | 增加材料及连接件，重新检查翼板强度与碰撞载荷 | 1–2 人日 |
| 用固定长度隔套限定预紧，供应商验收压筋 | 现场只按止肩装配，不试档、不反复推轴环 | 需要波垫力位移曲线、轴向公差与工厂量规 | 1–2 人日 |
| 单一轮型配置与故障注入回归 | 防止 Ø100 混用，能复测重启及边沿问题 | 增加状态、配置迁移和台架夹具 | 2–3 人日 |
| 防卷独立检测，增加旋转和夹点防护 | 掉电、误确认和软件停机后仍有防线 | 需要空间，防护件要校核范围与强度 | 2–4 人日 |

### 先保留车载开关，七芯理由有条件成立

现有分配占 6 芯，空 1 芯，两路独立回传直接增加 2 芯确实超出。成本和有限采购周期支持保留车载方案。不能由此推导固定端必然要改 GX16。若重做固定安全盒，可把停机和 +X 硬件逻辑放在固定端，重新分配许可和反馈，列完整断线真值表后再选插头。不得合并 −X 与停机输入。开关焊片引线要做独立应力释放，避免拉扯弹片。

### 单圈挡块与双向起摆冲突，但仍需防卷

从最低点往两个方向各转半圈到顶点且要越顶纠偏，确实难以使用同平面固定挡块。可评估带空程的多圈限转机构或独立多圈检测。具体行程要大于两侧正常起摆和纠偏所需，小于线束允许扭转减去停机后惯性余转。需先定线束允许圈数与弯曲半径。1.5 圈只是软件阈值，无断电后保护。首次确认应独立于 GO，手势不能证明已解缠。

## ⑤ 对回馈、支路保护与实测的意见

### 27 V 不能作为整机通用放行值

[能量与验收 112-119](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Wiring_Guide.md#L112-L119)　·　[首测 147-155](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Rail_Interface.md#L147-L155)　·　[V4 手册公开镜像](https://www.scribd.com/document/1013216418/DengFOC-V4%E4%BA%A7%E5%93%81%E6%89%8B%E5%86%8C)　·　[ADI 电气工作范围](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.08.pdf#page=75)

可查到的 V4 手册镜像只支持 12–24 V 供电，未取得厂商确认的整板瞬态幅度、持续时间及重复次数。27 V 对它没有验收依据。TMC2209 芯片用内部稳压器时工作上限 29 V，27 V 可作为该支路的初步工程目标，仍要核对模块、电容、底板、反接保护与测量不确定度。芯片额定值不能替代整板。若 V4 只许到 24 V，24 V 电源正偏差和正常纹波可能已占满窗口。先取得厂商书面上限，必要时保留适配器、改用有明确回馈处理能力的稳压供电级或匹配额定的驱动板。

按资料的 0.75 kg、0.7 m/s 计算小车 0.184 J，加转子带轮估计 0.06、飞轮 0.383 和落摆 0.239，共约 0.866 J。[仿真质量定义 39-45](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/calc/cart_sim.py#L39-L45) 明确没把摆算入小车，移动摆件约 0.163 kg 另带约 0.040 J 的平移动能。Ø100 在同一 120 rad/s 时仅轮系约 0.717 J。不同峰值未必同时出现，真正进各支路的比例和耦合项未知。EN 高、断电与自由滑行不能证明回馈恒为零。缓冲器也不能吸收所有飞轮能量。

以 200 µF 作为示例，24→27 V 只接受 ½CΔ(V²)=15.3 mJ。开关断开后两支路不可相加电容。26.5→27 只剩 2.675 mJ，若净回灌 100 W，约 26.8 µs 就耗尽。峰值保持档若没有带宽和捕获时间依据，不可作为验收仪器。

### 26.5 / 25.5 V 和 5–10 Ω 只够作待验证的候选值

必须同时满足 **正常最高电压含纹波 < 最低关断阈值**、全公差下滞回有效，以及 **最高开通阈值 + 响应期间上升量 + 寄生尖峰 + 测量误差 < 支路允许上限**。以 27 V 为例，开通点仅有 0.5 V 名义余量。若门限总偏差 +2%，开通就会达到 27.03 V。没有满足这些不等式的窗口时，必须更改供电设计。

| 电阻 | 26.5 V 时电流 | 瞬时功率 | 假设吸收 0.9 J 所需等效导通时间 |
| --- | --- | --- | --- |
| 5 Ω | 5.30 A | 140.45 W | 6.41 ms |
| 10 Ω | 2.65 A | 70.23 W | 12.82 ms |

以上按恒压近似。校核最大回馈电流、开关管脉冲安全工作区、比较器失电行为、电阻单脉冲与重复脉冲曲线、短路失效及热熔保护。按各母线负载侧最短回路布置，P3 断开不互相反供。外置铝盒可以，但首版就应固定连接器、保险、导线、散热、安装孔和应力释放空间。小车端要计入质量，长线引入的电感要用本地保护处理。禁止先撞过压再补保护。

### P5B 先改料号和安装点，再定保持电流

[P1–P6 35-41](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/05_BOM/BOM_V3.md#L35-L41)　·　[R7–R16 120-133](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/05_BOM/BOM_V3.md#L120-L133)　·　[分支描述 118-119](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/01_Docs/Wiring_Guide.md#L118-L119)　·　[Littelfuse RXEF 数据表](https://www.littelfuse.com/assetdocs/littelfuse_ptc_radial_leaded_rxef_datasheet?assetguid=e9a7b6b3-79ce-478c-a39a-0a70ee48ccec#page=2)

| 型号 | 保持 / 动作，20 °C | 40 / 60 °C 保持 | 额定及最大动作时间 | 结论 |
| --- | --- | --- | --- | --- |
| RXEF110 | 1.10 / 2.20 A | 0.89 / 0.69 A | 72 VDC，40 A 最大故障电流规格。5.5 A 时最长 8.2 s | 耐压满足 24 V。4 A 下不能照搬 8.2 s。 |
| RXEF150 | BOM 写 1.5 / 3 A | 无可用依据 | 该原厂 RXEF 表没有此型号 | 暂停按泛称采购，要求具体制造商与订货号。 |
| RXEF135 / 160 | 1.35 / 2.70 A 或 1.60 / 3.20 A | 按相应温度曲线核算 | 6.75 A 时 9.6 s 或 8 A 时 11.4 s | 仅供比较，不能直接替换。 |

**电流路径**　P5 后立即在导轨端分叉并分别保护。一路到 TMC VM，另一路先过支路保护再进入 0.3 mm² 拖链线和 GX12，随后分给常电限位和按钮后支路。现图把保护放在小车端，拖链中途短路电流根本不经过它。第 7 芯回送是按钮后的 24 V，4.7 kΩ 在远端，回送线中途短路也要核对源端保护。P3、GX12 的 DC 电压、每针电流、温升和开断能力要落实到具体料号。R11 只列每针 ≥3 A。保险丝和座也要查 DC 分断额定。

**协调判据**　4 A 慢断在额定电流不保证断开，限流或打嗝电源可能令 PPTC 反复冷却。若电源先关断，必须证明其故障峰值、持续时间、重启能量及连接点温升均可接受。PPTC 动作后有残余电流且可自恢复，不能充当停机锁存。先取得适配器短路时序，用热态母线电流与启动脉冲选保持值，不能把 0.9 A 相电流当 VM 平均值。无可证明的配合时，采用源端有确定限流、超时和锁断的支路保护，保留匹配导线的总保险。

### 实机验证顺序与最小回归集

1. 先冻结供应件图纸、全量紧固件 CAD 与工具路径、无胶支承和电气单线图。工厂按样件量规、图纸和功能验收出货。现场无需再选档、移凸轮或补孔。
2. 断电查线。受控限能源、功率输出隔离、无人接近运动区，验证两路状态及 EN 实际波形。覆盖 USB 在位、许可在各状态掉落、故障恢复、旧命令、7 芯断线和欠压重启。停机与重新启动分开验收。
3. 在设备允许范围内，用可控负载和限能条件验证保护与母线，示波器同步采 V4、VM、按钮后节点和 EN。检查带宽、接地与探头额定。保护、固定停机和防护通过后，才逐级加速度与负载。
4. 通过独立位置基准验证回零和点动。记录 Wi-Fi 忙时命令、STEP、实际位移、最差制动和滑行距离。用实测 2208 扭矩、移动总质量、摩擦和延迟重跑两轮型，再分别放行 A、B、C。不要靠手挡车、推倒摆或触摸发热元件判定安全。

## 复核证据与复算说明

核对指定提交的源文件、提交的干涉报告、3 份 DXF 和 19 个二进制 STL。网格检查采用直线与三角面求交，按坐标排序去重。43 条截面见 [STL 截面表](stl_sections.csv)。未重跑完整 CadQuery / FCL 整机扫掠、ESP32 PlatformIO 构建或实机测试。厂商额定值以链接所列版本为限。淘宝具体批次、库存和物流未核验。

**主机复测**　Windows 工作区单独使用 Zig 0.14.1 的 C++ 编译器，C++17，O1，通过编译参数提供 M_PI。直接使用 [原版测试](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/test/host/test_core.cpp)、[核心](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.cpp) 和 [头文件](https://github.com/zzzzz112412/reaction-wheel-pendulum/blob/c87a7cc98281f8d9278d3e4e079f55ef081b967d/04_Firmware/lib/MomentumCore/src/MomentumCore.h)。62 项 PASS。另将同一核心链接 [补充用例](repro_r3.cpp) 得到以下输出。该测试不包含 ESP32 外设、网页线程和实际电机队列。

```text
while open: fault=fell over permitLost=1 armed=1
restored without a new GO: SWINGUP
UNWOUND without ZERO, 2 rad/s: 1
known after 500ms interval, both samples valid: 1
A jog late: control loop late homed=1
B pulse with wheel sensor lost: PULSE wheelEnable=1
DIR_TEST running continuously after 20s: busy=1
actual +X, initial +0 deg: cart moved towards +X (or the pivot sign is wrong): check SIGNP, then SIGNX
actual +X, initial +3 deg: SEEK
actual +X, initial +4 deg: SEEK
```

[独立模型脚本](recheck_r3.py) 只需 Python 与 NumPy。[非线性扫描脚本](sweep_r3.py) 从原提交的 `01_Docs/calc` 目录运行或将该目录加入 PYTHONPATH，调用现有脚本并显式给定增益。[完整原始输出](test_results.txt) 收录两组 C++ 与两组 Python 结果。配套文件及复现命令见 [README](README.md)。
