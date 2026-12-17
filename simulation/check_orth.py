# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
# 校验每个 world 旋转矩阵的正交性/行列式
for c in g["components"]:
    a = np.asarray(c["world"], float)
    r = a[:9]; t = a[9:12]
    R = np.array([[r[0],r[3],r[6]],[r[1],r[4],r[7]],[r[2],r[5],r[8]]])
    det = np.linalg.det(R)
    orth = np.max(np.abs(R@R.T - np.eye(3)))
    if abs(det-1) > 1e-3 or orth > 1e-2:
        print(f"{c['link_name'][:26]:<26} det={det:.3f} orth={orth:.3f}")
print("done (只列出不正交/行列式异常的)")
# 同时打印原始 9 个数看是否行列混了
for c in g["components"]:
    if c["link_name"]=="DaBi2_1_1":
        a=np.asarray(c["world"],float)
        print("raw r9=", np.round(a[:9],3))
        print("raw t=", np.round(a[9:12],3))
