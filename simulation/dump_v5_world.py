# -*- coding: utf-8 -*-
import json, numpy as np
p = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5\graph.json"
d = json.load(open(p, encoding="utf-8"))
for c in d["components"]:
    w = np.array(c["world"]).reshape(4, 4)
    t = w[:3, 3]
    print(f"{c['name']:42s} t={np.round(t,3)} fixed={c.get('fixed')}")
