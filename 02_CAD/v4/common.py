"""V4 公共尺寸和工具。坐标系与 v3/api_scripts/j_parts.cs 相同：
Z = 转轴（向外/向电机为正），Y 向上，X 沿桌沿；原点在臂毂内端面中心。单位 mm。"""
import math
import cadquery as cq

HC = 23.0            # 轴心到型材顶面
YP = -HC             # 型材顶面
PZF, PZB = -32.0, -52.0   # 型材前/后面（前面 = 桌沿）
RPZ0, RPZ1 = -58.5, -54.5  # AS5600 后板
L_ARM = 120.0
# 小车版（01_Docs/Rail_Interface.md v1，2026-12-15）：2020 小车段骑在 MGN12H 滑块上，G 字夹改夹 2040 导轨座
SEG_X0, SEG_X1 = -135.0, 45.0      # 2020 小车段 X 起止（180 mm）
DY_BASE = -39.0                    # 2040 顶面（Y −62）相对 V3 的型材顶面（Y −23）下移 39 mm；桌面 Y −82
CLAMP_X = (-375.0, 285.0)          # G 字夹在 2040 两端
CART_TRAVEL = 150.0                # 小车行程 ±150（硬限位 ±155）        # 轴心到电机轴心
Z_ROTOR_TOP = 34.0   # 电机转子顶面（飞轮贴合面），见 j_asm.cs：飞轮 Tr(Rfw, 0, 120, 38)

# 统一造型语言（所有 V4 打印件）
CH = 0.8             # 外轮廓统一倒角 C0.8
FIL = 1.5            # 外凸角统一圆角 R1.5（平面内的轮廓拐角）
TRI_SIDE = 4.6       # 三角镂空：边长（来自 02_CAD/Templates/reviewed_clean_* 样式，边长 4.2–4.6）
TRI_R = 0.45         # 三角镂空的角部圆角
TRI_PITCH = 7.5      # 三角镂空：同排间距（模板 7.5）
TRI_ROW = 6.5        # 三角镂空：排距（模板 6.5）
TRI_DEPTH = 1.0      # 盲孔深度（不开通，强度不受影响）

FRONT = "XY"   # SolidWorks 前视基准面（法向 Z）
TOP = "XZ"     # 上视基准面（法向 Y）
RIGHT = "YZ"   # 右视基准面（法向 X）


def ext_xy(sk_fn, z0, z1):
    """在 XY 平面画草图，沿 Z 从 z0 拉到 z1。sk_fn(wp)->wp（已闭合）。"""
    wp = cq.Workplane("XY", origin=(0, 0, z0))
    return sk_fn(wp).extrude(z1 - z0)


def poly_xy(pts, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)


def circ_xy(x, y, r, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).center(x, y).circle(r).extrude(z1 - z0)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl_x(y, z, r, x0, x1):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).center(y, z).circle(r).extrude(x1 - x0)


def cyl_y(x, z, r, y0, y1):
    # XZ 平面：局部 x = X，局部 y = Z，法向 -Y，所以从 y1 往 -Y 拉
    return cq.Workplane("XZ", origin=(0, y1, 0)).center(x, z).circle(r).extrude(y1 - y0)


def hex_x(y, z, s, x0, x1):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).center(y, z).polygon(6, s / math.cos(math.pi / 6)).extrude(x1 - x0)


def hex_y(x, z, s, y0, y1):
    return cq.Workplane("XZ", origin=(0, y1, 0)).center(x, z).polygon(6, s / math.cos(math.pi / 6)).extrude(y1 - y0)


def rev_z(rz):
    """绕 Z 轴旋转 (r, z) 多边形。XZ 工作面的局部 y 就是全局 Z。"""
    return cq.Workplane("XZ").polyline([(r, z) for r, z in rz]).close().revolve(360, (0, 0, 0), (0, 1, 0))


def rounded_triangle(side, r, up=True):
    """圆角正三角形（中心在原点）的 2D 点列，用 sketch 做圆角。"""
    h = side * math.sqrt(3) / 2
    s = 1 if up else -1
    pts = [(-side / 2, -s * h / 3), (side / 2, -s * h / 3), (0, s * 2 * h / 3)]
    return pts


def tri_prism(cx, cy, side, r, up, z0, z1, plane_fn=None):
    pts = rounded_triangle(side, r, up)
    sk = cq.Sketch().polygon([(cx + x, cy + y) for x, y in pts] + [(cx + pts[0][0], cy + pts[0][1])])
    if r > 0:
        sk = sk.vertices().fillet(r)
    return cq.Workplane("XY", origin=(0, 0, z0)).placeSketch(sk).extrude(z1 - z0)


def tri_lattice(w, h, side=TRI_SIDE, pitch=TRI_PITCH, row=TRI_ROW, margin=2.0):
    """在 w×h 的矩形（中心在原点）里排交错三角形，返回 [(x, y, up)]。"""
    hh = side * math.sqrt(3) / 2
    out = []
    nrow = int((h - 2 * margin - hh) // row) + 1
    y0 = -(nrow - 1) * row / 2
    for j in range(nrow):
        y = y0 + j * row
        ncol = int((w - 2 * margin - side) // (pitch / 2)) + 1
        x0 = -(ncol - 1) * pitch / 4
        for i in range(ncol):
            x = x0 + i * pitch / 2
            up = (i + j) % 2 == 0
            # 12-18：tri_prism 按形心定位，交错的正/倒三角上下错开 hh/3，斜边之间只剩约 0.4 mm（FDM 打不出来）。
            # 这里按外接框中心对齐（正三角往下挪 hh/6、倒三角往上挪 hh/6），斜边间隙 = (pitch/2 − side/2)·sin60。
            out.append((x, y - (hh / 6 if up else -hh / 6), up))
    return out
