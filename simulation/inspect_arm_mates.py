# -*- coding: utf-8 -*-
import json, numpy as np, os
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
KW = ["大臂", "小臂", "四轴臂", "DM-J4340", "五轴", "底座"]
for e in g["edges"]:
    txt = e["a"] + e["b"]
    if any(k in txt for k in KW):
        ap = e.get("axis_point"); ad = e.get("axis_dir")
        print(f"{e['a'][:20]:<20} - {e['b'][:20]:<20} {e['types']}")
        if ap:
            print("   axis pt", np.round(ap, 3), "dir", np.round(ad, 3))
        # 同心孔半径
        for m in e["mates"]:
            if m["type"] == "CONCENTRIC":
                print("   concentric pts", np.round(m["points"], 3), "r", m["radii"])
