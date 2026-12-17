# -*- coding: utf-8 -*-
"""Compute each active hinge's world axis from the concentric mate in graph.json,
then report what the chain expects (parent->child) and whether yaml supplied it.
"""
import json, os, numpy as np, collections

PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(PKG, "graph.json"), encoding="utf-8"))
comps = {c["name"]: c for c in d["components"]}
adj = collections.defaultdict(list)
for e in d["edges"]:
    adj[e["a"]].append(e); adj[e["b"]].append(e)

pairs = [
    ("底盘1-1", "机械臂底座-1"),
    ("机械臂底座-1", "大臂2_1-1"),
    ("大臂2_1-1", "小臂_1-1"),
    ("小臂_1-1", "四轴臂-2"),
    ("四轴臂-2", "五轴固定-1"),
    ("五轴固定-1", "ZDT_X28_L32Motor.STEP-1"),
]
def w(n): return np.array(comps[n]["world"]).reshape(4, 4)

for p, c in pairs:
    hit = None
    for e in adj[p]:
        other = e["b"] if e["a"] == p else e["a"]
        if other == c:
            hit = e; break
    if hit and hit.get("axis_dir"):
        ax = np.array(hit["axis_dir"])
        pt = np.array(hit["axis_point"])
        print(f"{p} -> {c}")
        print(f"  axis_dir={np.round(ax,4)}  point={np.round(pt,4)}")
    else:
        print(f"{p} -> {c}  NO concentric axis (mate types={hit['types'] if hit else 'none'})")
