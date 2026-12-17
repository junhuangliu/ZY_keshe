# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
groups = json.load(open(os.path.join(HERE, "tree_groups.json"), encoding="utf-8"))
by_name = {c["name"]: c for c in g["components"]}

# 各零件世界平移在世界 X/Y/Z 上的散布（mm），看哪个方向是底盘平面
allt = {}
for c in g["components"]:
    allt[c["name"]] = np.asarray(c["world"],float).reshape(4,4)[:3,3]*1000

def span(names):
    T = np.array([allt[n] for n in names if n in allt])
    return T.min(0).round(1), T.max(0).round(1), (T.max(0)-T.min(0)).round(1)

for grp, names in groups.items():
    lo, hi, sp = span(names)
    print(f"【{grp}】 span(mm) X={sp[0]:6.1f} Y={sp[1]:6.1f} Z={sp[2]:6.1f}  范围X[{lo[0]},{hi[0]}] Y[{lo[1]},{hi[1]}] Z[{lo[2]},{hi[2]}]")

# 整车
T = np.array(list(allt.values()))
print("\n整车 span(mm) X", (T[:,0].max()-T[:,0].min()).round(1), "Y", (T[:,1].max()-T[:,1].min()).round(1), "Z", (T[:,2].max()-T[:,2].min()).round(1))
print("整车 min", T.min(0).round(1), "max", T.max(0).round(1))
