# -*- coding: utf-8 -*-
import json, os, numpy as np
PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(PKG, "graph.json"), encoding="utf-8"))
comps = {c["name"]: c for c in d["components"]}
def w(n):
    return np.array(comps[n]["world"]).reshape(4, 4)[:3, 3]
anchors = ["大臂2_1-1", "小臂_1-1", "四轴臂-2", "五轴固定-1", "ZDT_X28_L32Motor.STEP-1"]
for a in anchors:
    print(a, np.round(w(a), 3))
print("wheel1", np.round(w("75mm麦轮_右.stp-1"), 3))
# relative to base
base = w("底盘1-1")
for a in anchors:
    print("rel", a, np.round(w(a) - base, 3))
