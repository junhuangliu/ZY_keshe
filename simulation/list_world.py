# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
comp = {c["link_name"]: c for c in g["components"]}
for c in g["components"]:
    w = np.asarray(c["world"], float)
    t = w[9:12] if w.size == 16 else w[3:6]
    print(f"{c['link_name'][:30]:<30} mass={c['sw_mass']:.3f} world_t={np.round(t,3)}")
