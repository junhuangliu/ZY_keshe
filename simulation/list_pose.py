# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
rows = []
for c in g["components"]:
    w = np.asarray(c["world"], float)
    R = w[:9].reshape(3,3)
    t = w[9:12]
    rows.append((c["link_name"], c["name"], R, t, c["sw_mass"]))

# 找臂主干：DaBi2_1_1, XiaoBi_1_1, XiaoBi_2, SiZhouBi_2, WuZhouGuDing_1
def show(lk):
    for ln, name, R, t, m in rows:
        if ln == lk:
            print(f"\n== {ln} ({name}) mass={m:.3f}")
            print("R=\n", np.round(R,3))
            print("t=", np.round(t,3))
for lk in ["DaBi2_2_2","DaBi2_1_1","XiaoBi_1_1","XiaoBi_2","SiZhouGuDing_3","SiZhouBi_2","WuZhouGuDing_1","ZDT_X28_L32Motor_STEP_1"]:
    show(lk)
