"""精简版渲染：先跑 build_lean.py（写 _mesh/），再  xvfb-run -a python3 render_lean.py  → 预览/*.png"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
os.environ["RENDER_MESH"] = os.path.join(HERE, "_mesh")
os.environ["RENDER_OUT"] = os.path.join(HERE, "预览")
os.environ["RENDER_LEAN"] = "1"
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "整机"))
import render_full as RF  # noqa: E402

if __name__ == "__main__":
    RF.scene("精简版_主视觉.png", (480, 330, 760), (-40, 20, -40), x=30, deg=0, mode="A")
    RF.scene("精简版_低角度_模式C.png", (-330, -40, 520), (-30, 40, -40), x=-60, deg=-6, mode="C", view_angle=34)
    RF.scene("精简版_后方_驱动盒.png", (-420, 360, -720), (-40, -30, -60), x=60, deg=0, mode="B")
    RF.scene("精简版_飞轮特写.png", (150, 210, 260), (0, 120, 30), x=0, deg=0, mode="A", view_angle=30)
