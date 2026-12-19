"""整机总装（真实几何，不是包络）：V4 外观件 + 电子舱 + 导轨小车，放在同一个坐标系里。

做三件事：
  1. 把所有零件网格化，写 _mesh/（gitignore，给渲染和扫描用）和 整机_总装.glb（可以直接拖进浏览器/Windows 3D 查看器看）
  2. 全行程 × 整圈干涉扫描：小车 x = -157…+157，摆 360°，算最小间隙，写 整机_干涉检查.md
  3. 整机渲染图（render_full.py，用 VTK）

坐标：V3 全局坐标（02_CAD/v3/api_scripts/j_parts.cs）。原点在臂毂内端面的轴心，X 沿桌沿，Y 向上，
Z 指向摆臂（= 观众那一面，见 01_Docs/Design_Language.md）。
运行：  python build_full.py          （约 2–3 分钟，需要 cadquery trimesh python-fcl）
"""
import json
import math
import os
import sys
import tempfile

import cadquery as cq
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
for sub in ("v4", "rail", os.path.join("v3", "电子舱")):
    sys.path.insert(0, os.path.join(CAD, sub))

import build_v4 as BV  # noqa: E402
import common as C  # noqa: E402
import enclosure_v3 as E  # noqa: E402
import flywheel_v4 as FW  # noqa: E402
import parts_v4 as PV  # noqa: E402
import rail_v1 as R  # noqa: E402
import rail_cosmetics as RC  # noqa: E402

MESH = os.path.join(HERE, "_mesh")
TMP = tempfile.mkdtemp()

# 材质分组（渲染用）：resin 黑色树脂，brass 黄铜，alu 铝型材，steel 钢/外购件，pcb，glass 茶色视窗，belt 皮带，wood 桌面
# 运动分组：rot = 跟摆一起转（也跟小车走），cart = 跟小车走，fixed = 不动
PARTS = {}


def add(name, shape, group, mat):
    PARTS[name] = dict(shape=shape, group=group, mat=mat)


def build():
    # ---------------- 摆（转动件）
    fw_place = lambda s: s.translate((0, C.L_ARM, C.Z_ROTOR_TOP + FW.HUB_BOSS))  # 飞轮凸台贴转子，整个飞轮外移 2 mm
    # 默认飞轮 Ø85（Design_Review 第 8 节）；FLYWHEEL=100 / 120 环境变量切换
    fwp = {"120": FW.P, "100": FW.P100}.get(os.environ.get("FLYWHEEL"), FW.P85)
    FW.P = fwp  # build_v4.hardware() 按 FW.P 放飞轮螺栓
    add("飞轮", fw_place(FW.body(fwp)), "rot", "resin")
    add("黄铜环", fw_place(FW.metal_ring(fwp)), "rot", "brass")
    add("摆臂", PV.arm_v4(), "rot", "resin")
    add("走线槽盖", PV.arm_cover(), "rot", "resin")
    hw = BV.hardware()
    add("飞轮螺栓", hw["fw_bolts"], "rot", "steel")
    add("电机底座", hw["motor_base"], "rot", "steel")
    add("电机转子", hw["motor_bell"], "rot", "steel")
    add("电机端AS5600", hw["as5600_motor"], "rot", "pcb")
    add("转轴", hw["shaft"], "rot", "steel")
    add("轴环", hw["collar"], "rot", "steel")
    # ---------------- 小车上的货物
    seat, _ = PV.seat_v4(16.6, 0, ribs=True)   # 12-19 第 2 轮：FDM 压筋版（和轴承的过盈在 MATED 里）
    add("轴承座", seat, "cart", "resin")
    add("轴承", hw["bearing_out"], "cart", "steel")
    add("摆角AS5600", hw["as5600_pivot"], "cart", "pcb")
    add("2020小车段", hw["profile"], "cart", "alu")
    add("型材端盖+X", PV.end_cap(+1, C.SEG_X1), "cart", "resin")
    add("型材端盖-X", PV.end_cap(-1, C.SEG_X0), "cart", "resin")
    # 电子舱：它自己的 CAD 坐标是 (X, -Z, Y)，绕 X 转 -90° 回到全局
    to_global = lambda s: s.rotate((0, 0, 0), (1, 0, 0), -90)
    add("电子舱底壳", to_global(E.make_base()), "cart", "resin")
    add("电子舱顶盖", to_global(E.make_lid()), "cart", "resin")
    add("电子舱视窗", to_global(E.make_window()), "cart", "glass")
    add("V4主板", to_global(E.make_board_env()), "cart", "pcb")
    add("滑块转接板", RC.carriage_plate_v2(), "cart", "resin")
    mv = R.env_moving(0)
    add("MGN12H滑块", mv["MGN12H"], "cart", "steel")
    add("开关支架+X", R.switch_bracket(+1), "cart", "resin")
    add("开关支架-X", R.switch_bracket(-1), "cart", "resin")
    add("限位开关+X", R.switch_body(+1), "cart", "pcb")
    add("限位开关-X", R.switch_body(-1), "cart", "pcb")
    add("开关滚轮+X", R.switch_roller_free(+1), "cart", "steel")
    add("开关滚轮-X", R.switch_roller_free(-1), "cart", "steel")
    add("撞击钉+X", R.strike_screw(+1), "cart", "steel")
    add("撞击钉-X", R.strike_screw(-1), "cart", "steel")
    for i, bp in enumerate(R.belt_plates_placed()):
        add(f"皮带压板{i + 1}", bp, "cart", "resin")
    add("拖链连接块", R.chain_tab(), "cart", "resin")
    for k, v in R.fasteners_moving().items():
        add(k, v, "cart", "steel")
    # ---------------- 固定件
    st = R.env_static()
    add("2040导轨座", st["2040"], "fixed", "alu")
    add("MGN12导轨", st["MGN12导轨"], "fixed", "steel")
    add("42步进", st["42步进"], "fixed", "steel")
    add("带轮", st["带轮"], "fixed", "steel")
    add("惰轮", st["惰轮"], "fixed", "steel")
    add("驱动座", R.drive_seat(), "fixed", "resin")
    add("驱动座盖", R.drive_lid(), "fixed", "resin")
    add("电机板", R.motor_plate(), "fixed", "resin")
    add("电机轴", st["电机轴"], "fixed", "steel")
    add("电机罩", RC.motor_hood(), "fixed", "resin")
    add("刻度尺-X", RC.scale_strip(-1), "fixed", "resin")
    add("刻度尺+X", RC.scale_strip(+1), "fixed", "resin")
    add("惰轮座", R.idler_seat(), "fixed", "resin")
    add("缓冲座+X", R.damper_seat(+1), "fixed", "resin")
    add("缓冲座-X", R.damper_seat(-1), "fixed", "resin")
    # 顶杆按压到底画：顶杆会被撞击钉压进去，按伸出画会在接触点以外算出假干涉。
    # 顶杆和撞击钉的真实接触（每个 x 按实际压缩量）在 rail_v1.check 里核对。
    # 第 4 轮：按用到的最大行程 DAMP_USE 5.8 画（顶杆端面缩进墙面 1.65，撞击钉头进墙上 Ø7 沉孔）。按 DAMP_PROUD 画时
    # 顶杆端面和墙面齐，x = ±160 后伸臂端面贴墙就会算出和顶杆 0 间隙的假干涉。
    add("缓冲器+X", R.damper(+1, R.DAMP_USE), "fixed", "steel")
    add("缓冲器-X", R.damper(-1, R.DAMP_USE), "fixed", "steel")
    add("驱动座扳手通道", R.drive_seat_tool_paths(), "tool", "tool")
    add("急停蘑菇头", R.estop_head(), "fixed", "steel")
    for k, v in R.fasteners_static().items():
        add(k, v, "fixed", "steel")
    add("限位凸轮+X", R.limit_cam(+1), "fixed", "resin")
    add("限位凸轮-X", R.limit_cam(-1), "fixed", "resin")
    add("F夹+X", RC.fclamp_env(RC.FC_X[1]), "fixed", "steel")
    add("F夹-X", RC.fclamp_env(RC.FC_X[0]), "fixed", "steel")
    add("F夹垫块+X", RC.clamp_pad(RC.FC_X[1]), "fixed", "resin")
    add("F夹垫块-X", RC.clamp_pad(RC.FC_X[0]), "fixed", "resin")
    add("拖链固定段", st["拖链固定段"], "fixed", "belt")
    add("桌面", C.box(-520, 420, R.TABLE_Y - 118, R.TABLE_Y, -420, C.PZF), "fixed", "wood")


def to_mesh(name, shape, tol=0.08):
    p = os.path.join(TMP, "m.stl")
    cq.exporters.export(shape, p, tolerance=tol, angularTolerance=0.25)
    m = trimesh.load(p)
    os.makedirs(MESH, exist_ok=True)
    m.export(os.path.join(MESH, name + ".stl"))
    return m


def meshes():
    out = {}
    for n, d in PARTS.items():
        out[n] = to_mesh(n, d["shape"])
    json.dump({n: dict(group=d["group"], mat=d["mat"]) for n, d in PARTS.items()},
              open(os.path.join(MESH, "_parts.json"), "w"), ensure_ascii=False, indent=1)
    return out


# 本来就贴在一起或者套在一起的（装配接触，不算干涉）
MATED = {
    frozenset(p) for p in [
        ("转轴", "轴承"), ("转轴", "轴环"), ("转轴", "摆臂"), ("转轴", "轴承座"), ("转轴", "摆角AS5600"),
        ("轴承", "轴承座"), ("轴环", "轴承"), ("轴环", "轴承座"),
        ("摆臂", "电机底座"), ("电机底座", "电机转子"), ("电机转子", "飞轮"), ("飞轮", "黄铜环"), ("飞轮", "飞轮螺栓"),
        ("黄铜环", "飞轮螺栓"), ("摆臂", "走线槽盖"), ("摆臂", "电机端AS5600"), ("电机底座", "电机端AS5600"),
        ("轴承座", "2020小车段"), ("轴承座", "摆角AS5600"), ("型材端盖+X", "2020小车段"), ("型材端盖-X", "2020小车段"),
        ("电子舱底壳", "2020小车段"), ("电子舱底壳", "电子舱顶盖"), ("电子舱顶盖", "电子舱视窗"),
        ("电子舱底壳", "V4主板"), ("滑块转接板", "2020小车段"), ("滑块转接板", "MGN12H滑块"),
        ("MGN12H滑块", "MGN12导轨"), ("MGN12导轨", "2040导轨座"), ("2040导轨座", "桌面"), ("2040导轨座", "F夹垫块+X"),
        ("2040导轨座", "F夹垫块-X"), ("F夹+X", "F夹垫块+X"), ("F夹-X", "F夹垫块-X"), ("F夹+X", "桌面"), ("F夹-X", "桌面"),
        ("驱动座", "2040导轨座"), ("驱动座", "桌面"), ("驱动座", "驱动座盖"), ("驱动座", "42步进"), ("42步进", "带轮"),
        ("驱动座", "带轮"), ("电机板", "42步进"), ("电机板", "驱动座"), ("电机板", "电机罩"), ("电机轴", "带轮"), ("电机轴", "42步进"), ("惰轮座", "惰轮"), ("惰轮座", "2040导轨座"), ("惰轮座", "桌面"), ("缓冲座+X", "2040导轨座"),
        ("缓冲座-X", "2040导轨座"), ("缓冲器+X", "缓冲座+X"), ("缓冲器-X", "缓冲座-X"), ("限位凸轮+X", "2040导轨座"),
        # 设计接触（rail_v1.check 单独按几何规则核对）：滚轮压在凸轮上、撞击钉顶缓冲器顶杆
        ("开关滚轮+X", "限位凸轮+X"), ("开关滚轮-X", "限位凸轮-X"), ("撞击钉+X", "缓冲器+X"), ("撞击钉-X", "缓冲器-X"),
        ("开关滚轮+X", "限位开关+X"), ("开关滚轮-X", "限位开关-X"), ("撞击钉+X", "滑块转接板"), ("撞击钉-X", "滑块转接板"),
        ("皮带压板1", "滑块转接板"), ("拖链连接块", "滑块转接板"), ("驱动座盖", "急停蘑菇头"),
        *[("皮带压板1", f"压板螺钉{x:+.0f}") for x in R.BP_SCREWS[0]], *[("滑块转接板", f"压板螺钉{x:+.0f}") for x in R.BP_SCREWS[0]],
        *[(p, f"连接块螺钉{x:+.0f}") for x, _ in R.TAB_SCREWS for p in ("滑块转接板", "拖链连接块")],
        *[(p, f"缓冲座螺钉{sg:+d}_{dx:.0f}") for sg in (1, -1) for dx in R.DS_SCREWS
          for p in (f"缓冲座{'+X' if sg > 0 else '-X'}", "2040导轨座")],
        ("限位凸轮-X", "2040导轨座"), ("开关支架+X", "滑块转接板"), ("开关支架-X", "滑块转接板"), ("限位开关+X", "开关支架+X"),
        ("限位开关-X", "开关支架-X"), ("拖链固定段", "桌面"), ("拖链固定段", "驱动座"), ("F夹垫块+X", "桌面"),
        ("F夹垫块-X", "桌面"), ("F夹+X", "2040导轨座"), ("F夹-X", "2040导轨座"), ("驱动座盖", "42步进"),
        ("电机罩", "42步进"), ("电机罩", "驱动座"), ("刻度尺-X", "2040导轨座"), ("刻度尺+X", "2040导轨座"), ("刻度尺-X", "刻度尺+X"),
    ]
}


def sweep(M):
    """逐对检查：每个运动件对每个“没和它配合”的零件单独算最小距离（只取最近的那个会被配合面挡住，漏掉别的）。"""
    groups = {g: [n for n, d in PARTS.items() if d["group"] == g] for g in ("rot", "cart", "fixed")}
    best = {}

    def mgr(names, n, transforms=None):
        m = trimesh.collision.CollisionManager()
        for o in names:
            if o != n and frozenset((n, o)) not in MATED:
                m.add_object(o, M[o], transform=None if transforms is None else transforms[o])
        return m

    def note(a, b, d, where):
        k = (a, b)
        if k not in best or d < best[k][0]:
            best[k] = (d, where)

    fixed_for = {n: mgr(groups["fixed"], n) for n in groups["cart"] + groups["rot"]}
    # 12-19 第 2 轮评审：原来只扫到 ±156。现在含开关动作区、缓冲器接触（154.2）和硬止挡前 0.1 mm（159.9）。
    # 第 3 轮评审 P1-08：两端闭区间，含硬止挡 ±160（撞击钉 ↔ 缓冲器 / 墙在 MATED 里，其余照查）
    xs = list(range(-155, 156, 10)) + [s * v for s in (1, -1) for v in (148, 150, 152, 154.2, 156, 158, 159.9, 160)]
    # 第 4 轮：x = ±160 时后伸臂端面贴在缓冲座墙面上 = 设计的硬止挡接触（间隙 0）。只在这两个点、只对这一对零件
    # 改成“精确重叠体积 ≤ 0.5 mm³”判定，其余零件照常按最小间隙查。
    wall = {160: "缓冲座+X", -160: "缓冲座-X"}
    for x in xs:
        T = trimesh.transformations.translation_matrix([x, 0, 0])
        for n in groups["cart"]:  # 小车货物 ↔ 固定件
            m_ = fixed_for[n]
            if x in wall and n == "滑块转接板":
                m_ = mgr([o for o in groups["fixed"] if o != wall[x]], n)
                # FCL 的网格穿透深度对非凸件不可靠，用 OCC 精确求交体积（贴合 = 0，> 0.5 mm³ 算干涉，和静态检查同一标准）
                v = PARTS[n]["shape"].val().translate(cq.Vector(x, 0, 0)).intersect(PARTS[wall[x]]["shape"].val()).Volume()
                ok = math.isfinite(v) and v <= 0.5
                note(n, wall[x] + "（贴墙）", 99.0 if ok else -1.0, f"x={x}, 重叠 {v:.3f} mm³")
            d, other = m_.min_distance_single(M[n], transform=T, return_name=True)
            note(n, other, d, f"x={x}")
        cart_t = {o: T for o in groups["cart"]}
        for n in groups["rot"]:
            cm = mgr(groups["cart"], n, cart_t)
            for deg in range(0, 360, 10):
                RT = T @ trimesh.transformations.rotation_matrix(math.radians(deg), [0, 0, 1])
                for m_ in (fixed_for[n], cm):
                    if not m_._objs:
                        continue
                    d, other = m_.min_distance_single(M[n], transform=RT, return_name=True)
                    note(n, other, d, f"x={x}, 摆 {deg}°")
    return best


# 设计上就有的过盈 / 插入：型材按实心方块画，插进槽里的定位键、挤压筋会算出重叠体积。
# 12-19 第 2 轮评审：原来整对跳过；现在每对给一个允许的最大重叠体积（mm³，= 设计值 + 约 10 %），超了照样算干涉。
DESIGNED_OVERLAP = {
    frozenset(("摆臂", "走线槽盖")): ("导轨挤压凸点（名义过盈 0.2）", None),
    frozenset(("2020小车段", "型材端盖+X")): ("十字销插进型材中心孔", None),
    frozenset(("2020小车段", "型材端盖-X")): ("十字销插进型材中心孔", None),
    frozenset(("2020小车段", "滑块转接板")): ("定位键插进 2020 底槽", None),
    frozenset(("2040导轨座", "刻度尺-X")): ("定位键插进 2040 槽", None),
    frozenset(("2040导轨座", "刻度尺+X")): ("定位键插进 2040 槽", None),
    frozenset(("2040导轨座", "F夹垫块+X")): ("定位键插进 2040 顶面槽", None),
    frozenset(("2040导轨座", "F夹垫块-X")): ("定位键插进 2040 顶面槽", None),
    frozenset(("42步进", "电机罩")): ("4 条挤压筋（名义过盈 0.2）", None),
    frozenset(("轴承座", "轴承")): ("轴承孔 12 条压筋（名义过盈 0.2）", None),
    frozenset(("2040导轨座", "限位凸轮+X")): ("定位键插进 2040 前面槽", None),
    frozenset(("2040导轨座", "限位凸轮-X")): ("定位键插进 2040 前面槽", None),
}
OVERLAP_LIMITS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "overlap_limits.json")


def static_check():
    """固定件之间（以及小车停在 x = 0、摆竖直时所有零件之间）的实体重叠体积。
    sweep() 只查运动件对其他零件；12-19 外部评审指出右 F 夹垫块和驱动座重叠没被发现，所以加这一项。
    配合面贴在一起的重叠体积是 0，不影响；超过 0.5 mm³ 就算干涉（包括 MATED 里的配对，防止“装进去”变成“穿进去”）。
    另外每个打印件必须是 1 个连通实体（F 夹垫块曾经是断开的两块）。"""
    names = list(PARTS)
    # 外购件近似外形本来就套在一起的（螺栓压进铜环孔、轴穿轴承……按名义尺寸画会有少量重叠），只查非配合的
    bad, solids = [], []
    for n in names:
        if PARTS[n]["mat"] == "resin":
            k = len(PARTS[n]["shape"].solids().vals())
            if k != 1:
                solids.append((n, k))
    bb = {n: PARTS[n]["shape"].val().BoundingBox() for n in names}

    def ov(a, b):
        A, B = bb[a], bb[b]
        return (A.xmin < B.xmax and B.xmin < A.xmax and A.ymin < B.ymax and B.ymin < A.ymax and A.zmin < B.zmax and B.zmin < A.zmax)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if not ov(a, b):
                continue
            mated = frozenset((a, b)) in MATED
            if mated and PARTS[a]["mat"] != "resin" and PARTS[b]["mat"] != "resin":
                continue
            try:
                v = PARTS[a]["shape"].val().intersect(PARTS[b]["shape"].val()).Volume()
            except Exception:  # noqa: BLE001  12-19 第 2 轮：求交失败 = 没验证 = 算错，不再跳过
                bad.append((a, b, float("nan"), mated))
                continue
            if not math.isfinite(v):   # 第 3 轮评审 P1-08：NaN 和任何数比较都是假，原来会被放过
                bad.append((a, b, float("nan"), mated))
                continue
            key = frozenset((a, b))
            if key in DESIGNED_OVERLAP:
                DESIGNED_SEEN[key] = v
                lim = _limits().get("|".join(sorted(key)))
                if lim is None and not SETTING_LIMITS:
                    bad.append((a, b, float("nan"), "上限表缺这一对"))   # 第 3 轮：缺键不再放行
                    continue
                if SETTING_LIMITS or v <= lim:
                    continue
            if v > 0.5:
                bad.append((a, b, v, mated))
    return bad, solids


DESIGNED_SEEN = {}
SETTING_LIMITS = "--set-limits" in sys.argv


def _limits():
    # 第 3 轮评审 P1-08：读不到上限表不再当成“全部放行”：缺表 = 每一对都缺键 = 全部算问题（--set-limits 时除外）
    try:
        d = json.load(open(OVERLAP_LIMITS, encoding="utf-8"))
        return {k: float(v) for k, v in d.items() if math.isfinite(float(v))}
    except Exception:  # noqa: BLE001
        return {}


def rail_check_result():
    """rail_v1.py 最近一次检查的结果文件；脚本改过（哈希对不上）或没有文件 = 未验证。"""
    import hashlib
    p = os.path.join(os.path.dirname(R.__file__), "rail_check.json")
    try:
        d = json.load(open(p))
        cur = hashlib.sha1(open(R.__file__, "rb").read()).hexdigest()
        return d if d.get("rail_v1_sha1") == cur else None
    except Exception:  # noqa: BLE001
        return None


def write_limits():
    """把这次算出来的设计重叠体积 × 1.1 存成上限（只在改了几何、核对过以后手动跑一次：python build_full.py --set-limits）。"""
    json.dump({"|".join(sorted(k)): round(v * 1.1 + 0.5, 1) for k, v in DESIGNED_SEEN.items()},
              open(OVERLAP_LIMITS, "w", encoding="utf-8"), ensure_ascii=False, indent=1)


def report(best, static=None):
    global RAIL_TXT
    rc = rail_check_result()
    RAIL_TXT = ("❌ 未验证：rail_v1.py 改过以后没重跑，或没有 rail_check.json" if rc is None else
                f"{rc['problems']} 处问题，{rc['positions']} 个位置，脚本哈希 {rc['rail_v1_sha1'][:8]}")
    rows = sorted(((d, a, b, w) for (a, b), (d, w) in best.items()), key=lambda r: r[0])
    # 每个运动件只列最近的那个
    seen, lines = set(), []
    for d, a, b, w in rows:
        if a in seen:
            continue
        seen.add(a)
        flag = "❌ 干涉" if d <= 0.0 else ("⚠️ < 2 mm" if d < 2.0 else "✓")
        lines.append(f"| {a} | {b} | {d:.1f} mm | {w} | {flag} |")
    bad = [r for r in rows if r[0] <= 0.0]
    sbad, solids = static if static else ([], [])
    stxt = ["", "## 静态检查：零件之间的实体重叠（小车 x = 0、摆竖直，含固定件之间）", ""]
    if sbad or solids:
        stxt += [f"- ❌ {a} ↔ {b}：重叠 {v:.1f} mm³{'（配合件，但穿进去了）' if m else ''}" for a, b, v, m in sbad]
        stxt += [f"- ❌ 打印件 {n} 是 {k} 块不相连的实体" for n, k in solids]
    else:
        stxt += ["- ✓ 没有重叠；所有打印件都是 1 个连通实体。"]
    lim = _limits()
    stxt += ["", "设计上就有的插入 / 过盈（型材按实心方块画，所以会算出重叠体积；超过上限照样算干涉）："] + [
        f"- {' ↔ '.join(sorted(k))}：{v[0]}，这次 {DESIGNED_SEEN.get(k, 0):.1f} mm³，上限 {lim.get('|'.join(sorted(k)), '—')} mm³"
        for k, v in DESIGNED_OVERLAP.items()]
    txt = ["# 整机干涉检查（真实几何，自动生成）", "",
           "由 `build_full.py` 生成：V4 外观件 + 电子舱 + 导轨打印件都用真实模型（不是包络），外购件（电机、轴承、导轨、滑块、"
           "F 夹（采购开口 200，装夹状态按喉深 70、导杆 20 × 8 近似）、V4 板元件、开关滚轮、RB0806 缓冲器）是按尺寸画的近似外形。"
           "小车 x = −155…+155 每 10 mm，外加 ±148 / 150 / 152 / 154.2 / 156 / 158 / 159.9 / 160（开关动作区、缓冲器接触、硬止挡前 0.1 mm 和贴墙），"
           "每个位置摆转一整圈（每 10°）。滚轮压凸轮、撞击钉压缓冲器是设计接触，按几何规则在 rail_v1.py 里核对"
           f"（{RAIL_TXT}）。本来就贴在一起的配合面（轴在轴承里、零件坐在型材上……）不算。", "",
           f"**结果：运动扫描 {'有 %d 处干涉' % len(bad) if bad else '没有干涉'}；静态检查 "
           f"{'有 %d 处问题' % (len(sbad) + len(solids)) if (sbad or solids) else '没有问题'}。导轨另检{'未通过或缺少记录' if rc is None or rc['problems'] else '通过'}。**", "",
           "| 运动件 | 最近的零件 | 最小间隙 | 出现在 | |", "|---|---|---|---|---|"] + lines + stxt
    open(os.path.join(HERE, "整机_干涉检查.md"), "w", encoding="utf-8").write("\n".join(txt) + "\n")
    print("\n".join(txt))
    return bad + sbad + solids + ([("rail_v1", "未验证或有问题", 0, "")] if (rc is None or rc["problems"]) else [])


def glb(M, x=40.0, deg=0.0):
    """一个摆竖直、小车在 x 的整机 GLB（带颜色），可以直接在 Windows 3D 查看器 / 浏览器里转着看。"""
    cols = dict(resin=[18, 18, 20, 255], brass=[200, 150, 60, 255], alu=[38, 39, 42, 255], steel=[120, 124, 130, 255],
                pcb=[20, 90, 50, 255], glass=[90, 60, 30, 150], belt=[30, 30, 32, 255], wood=[120, 92, 66, 255])
    sc = trimesh.Scene()
    T = trimesh.transformations.translation_matrix([x, 0, 0])
    RT = T @ trimesh.transformations.rotation_matrix(math.radians(deg), [0, 0, 1])
    for n, m in M.items():
        if n == "桌面" or PARTS[n]["group"] == "tool":
            continue
        g = PARTS[n]["group"]
        mm = m.copy()
        mm.apply_transform(RT if g == "rot" else (T if g == "cart" else np.eye(4)))
        mm.visual.face_colors = cols[PARTS[n]["mat"]]
        mm.apply_scale(0.001)  # glTF 用米
        sc.add_geometry(mm, node_name=n, geom_name=n)
    sc.export(os.path.join(HERE, "整机_总装.glb"))


if __name__ == "__main__":
    build()
    if "--static-only" in sys.argv:
        st = static_check()
        if "--set-limits" in sys.argv:
            write_limits()
        print("static:", st, {"|".join(sorted(k)): round(v, 1) for k, v in DESIGNED_SEEN.items()})
        missing = [k for k in DESIGNED_OVERLAP if k not in DESIGNED_SEEN]
        if missing and not SETTING_LIMITS:
            print("designed overlaps not seen:", missing)
        sys.exit(1 if (st[0] or st[1]) else 0)
    M = meshes()
    print("meshed", len(M), "parts")
    glb(M)
    st = static_check()
    print("static:", st)
    if "--no-sweep" not in sys.argv:
        bad = report(sweep(M), st)
        sys.exit(1 if bad else 0)
