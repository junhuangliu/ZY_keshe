# -*- coding: utf-8 -*-
import os, json
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
for c in g["components"]:
    print(f"{c['link_name']:<30} | {c['name']}")
