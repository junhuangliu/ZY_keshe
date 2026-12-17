# -*- coding: utf-8 -*-
"""Find, for each unresolved hinge pair, every concentric mate axis that touches
either the parent or child component, and its axis point, so we can map the real
rotor shaft to the correct anchor.
"""
import json, os, numpy as np, collections

PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(PKG, "graph.json"), encoding="utf-8"))
comps = {c["name"]: c for c in d["components"]}

pairs = [
    ("机械臂底座-1", "大臂2_1-1"),
    ("小臂_1-1", "四轴臂-2"),
    ("五轴固定-1", "ZDT_X28_L32Motor.STEP-1"),
]
def w(n): return np.array(comps[n]["world"]).reshape(4, 4)

# group membership
groups = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))
grp = {it: g for g, items in groups.items() for it in items}

for p, c in pairs:
    print(f"\n=== {p} [{grp.get(p)}] -> {c} [{grp.get(c)}] ===")
    for e in d["edges"]:
        a, b = e["a"], e["b"]
        if e.get("axis_dir") and (a in (p, c) or b in (p, c)):
            ax = np.array(e["axis_dir"]); pt = np.array(e["axis_point"])
            print(f"  {a} <-> {b}  axis={np.round(ax,3)} pt={np.round(pt,3)} types={e['types']}")
