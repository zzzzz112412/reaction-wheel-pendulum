"""把 _mesh/ 里的零件打包成动画用的 动画/model.json（每个零件一个节点 p0、p1…，坐标是总装坐标、单位米）
和 动画/parts.json（节点 → 中文名、运动分组、材质）。先跑 build_full.py 生成 _mesh/。"""
import json, os
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
MESH = os.path.join(HERE, "_mesh")
OUT = os.path.join(HERE, "动画")
WHEEL = {"飞轮", "黄铜环", "飞轮螺栓", "电机转子"}
PULLEY = {"带轮", "惰轮"}

parts = json.load(open(os.path.join(MESH, "_parts.json")))
sc = trimesh.Scene()
meta = []
for i, (n, d) in enumerate(parts.items()):
    m = trimesh.load(os.path.join(MESH, n + ".stl"))
    if n == "桌面":
        m = trimesh.creation.box(extents=[0.94, 0.118, 0.7])
        m.apply_translation([-0.05, -0.082 - 0.059, -0.032 - 0.35])
    else:
        m.apply_scale(0.001)
    g = d["group"]
    if n in WHEEL:
        g = "wheel"
    if n in PULLEY:
        g = "pulley_motor" if n == "带轮" else "pulley_idler"
    node = f"p{i}"
    sc.add_geometry(m, node_name=node, geom_name=node)
    meta.append(dict(id=node, name=n, group=g, mat=d["mat"]))
os.makedirs(OUT, exist_ok=True)
# glTF（JSON，缓冲区 base64 内嵌）：网页直接 fetch，不需要 .glb
open(os.path.join(OUT, "model.json"), "wb").write(trimesh.exchange.gltf.export_gltf(sc, embed_buffers=True)["model.gltf"])
json.dump(meta, open(os.path.join(OUT, "parts.json"), "w"), ensure_ascii=False)
print(len(meta), "parts", os.path.getsize(os.path.join(OUT, "model.json")) // 1024, "kB")
