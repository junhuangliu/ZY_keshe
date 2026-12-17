# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
W = {c["link_name"]: np.asarray(c["world"],float).reshape(4,4) for c in g["components"]}

# 底盘文件夹零件（从 tree_groups.json）
groups = json.load(open(os.path.join(HERE, "tree_groups.json"), encoding="utf-8"))
by_name = {c["name"]: c["link_name"] for c in g["components"]}

print("=== 底盘各零件世界平移/旋转（判断整体朝向与是否错位） ===")
for name in groups["底盘"]:
    lk = by_name.get(name)
    if lk is None: continue
    M = W[lk]; R = M[:3,:3]; t = M[:3,3]
    # 世界 Z 轴(装配竖直方向)在零件本地的映射；看 R 第三列
    print(f"{name[:30]:<30} t=({t[0]:+.3f},{t[1]:+.3f},{t[2]:+.3f}) R第三列={np.round(R[:,2],2)}")

# 找底盘主件底盘1-1 的 R 与 t
for c in g["components"]:
    if c["name"]=="底盘1-1":
        M=W[c["link_name"]]
        print("\n底盘1-1 4x4:\n", np.round(M,3))
        print("det R", round(np.linalg.det(M[:3,:3]),3))
