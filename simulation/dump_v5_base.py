import json, os
import numpy as np

base = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(base, "graph.json"), encoding="utf-8"))
comps = d["components"]
groups = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))
grp = {}
for g, items in groups.items():
    for it in items:
        grp[it] = g

def T(n):
    return np.array([c["world"] for c in comps if c["name"] == n][0]).reshape(4, 4)[:3, 3]

for c in comps:
    n = c["name"]
    if grp.get(n) == "底盘":
        t = T(n)
        print(f"[{grp.get(n)}] {n}  center=({t[0]:+.3f},{t[1]:+.3f},{t[2]:+.3f})")
