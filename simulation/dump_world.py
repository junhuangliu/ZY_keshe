# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
for c in g["components"]:
    if c["link_name"]=="DaBi2_1_1":
        w = c["world"]
        print("len", len(w))
        for i,v in enumerate(w):
            print(i, round(v,4))
        M = np.array(w).reshape(4,4)
        print("\nrow-major M:\n", np.round(M,3))
        R = M[:3,:3]
        print("det", round(np.linalg.det(R),4), "orth", round(np.max(np.abs(R@R.T-np.eye(3))),4))
