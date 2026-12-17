# -*- coding: utf-8 -*-
import os, json, numpy as np, trimesh, glob
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
assets = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "assets")
groups = json.load(open(os.path.join(HERE, "tree_groups.json"), encoding="utf-8"))
by_name = {c["name"]: c for c in g["components"]}

# 麦轮：本地轮轴方向 = 最薄/最短尺寸轴（轮胎径向宽）；看世界朝向
for name in [n for n in groups["底盘"] if "麦轮" in n]:
    c=by_name[name]; lk=c["link_name"]; M=np.asarray(c["world"],float).reshape(4,4)
    files=sorted(glob.glob(os.path.join(assets, lk+"*.stl")))
    if not files: continue
    m=trimesh.load(files[0]); ext=m.extents
    axle_local=np.argmin(ext)  # 轮轴沿最短(宽度)方向
    axle_world = M[:3,:3] @ np.eye(3)[axle_local]
    print(f"{name[:22]:<22} 本地轮轴={['X','Y','Z'][axle_local]} 世界轮轴={np.round(axle_world,2)} 尺寸={np.round(ext*1000,1)}")
