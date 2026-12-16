"""把三个激光切割 DXF 画成一张总览图（DXF/激光切割件总览.png），给店家看或下单前自查。"""
from pathlib import Path
import ezdxf
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from ezdxf.addons.drawing import RenderContext, Frontend
from ezdxf.addons.drawing.matplotlib import MatplotlibBackend

HERE = Path(__file__).parent
files = {"保底_飞轮_D120_304_t2": "Flywheel D120, 304 SS 2 mm", "保底_飞轮_D100_304_t2": "Flywheel D100, 304 SS 2 mm",
         "保底_摆臂_5052_t4": "Arm, 5052 Al 4 mm", "保底_后立板_5052_t3": "Rear plate, 5052 Al 3 mm"}
fig, axs = plt.subplots(1, 4, figsize=(22, 6), dpi=110)
for ax, (f, title) in zip(axs, files.items()):
    doc = ezdxf.readfile(HERE / "DXF" / f"{f}.dxf")
    Frontend(RenderContext(doc), MatplotlibBackend(ax)).draw_layout(doc.modelspace(), finalize=True)
    ax.set_title(title, fontsize=9)
    ax.set_aspect("equal")
fig.tight_layout()
fig.savefig(HERE / "DXF" / "激光切割件总览.png")
