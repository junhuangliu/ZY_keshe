# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
def mats(rec):
    a = np.asarray(rec["world"], float)
    r = a[:9]
    Rcol = np.array([[r[0],r[3],r[6]],[r[1],r[4],r[7]],[r[2],r[5],r[8]]])
    Rrow = r.reshape(3,3)
    return Rcol, Rrow, a[9:12]

targets = ["DaBi2_2_2","DaBi2_1_1","XiaoBi_1_1","XiaoBi_2","SiZhouGuDing_3","SiZhouBi_2","WuZhouGuDing_1"]
for c in g["components"]:
    if c["link_name"] in targets:
        Rcol, Rrow, t = mats(c)
        print(f"\n{c['link_name']}")
        print("  col det", round(np.linalg.det(Rcol),3), "row det", round(np.linalg.det(Rrow),3),
              "col orth", round(np.max(np.abs(Rcol@Rcol.T-np.eye(3))),3),
              "row orth", round(np.max(np.abs(Rrow@Rrow.T-np.eye(3))),3))
