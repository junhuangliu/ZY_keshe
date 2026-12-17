# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
W = {}
for c in g["components"]:
    W[c["link_name"]] = np.asarray(c["world"], float).reshape(4,4)

def rel(p, ch):
    Mp, Mc = W[p], W[ch]
    R = np.linalg.inv(Mp[:3,:3]) @ Mc[:3,:3]
    t = np.linalg.inv(Mp[:3,:3]) @ (Mc[:3,3]-Mp[:3,3])
    return R, t

pairs = [("DiPan1_1","JiXieBiDiZuo_1"),("DaBi2_2_2","DaBi2_1_1"),
         ("DaBi2_1_1","XiaoBi_1_1"),("XiaoBi_1_1","XiaoBi_2"),
         ("XiaoBi_2","SiZhouGuDing_3"),("SiZhouGuDing_3","SiZhouBi_2"),
         ("SiZhouBi_2","WuZhouGuDing_1"),("WuZhouGuDing_1","ZDT_X28_L32Motor_STEP_1")]
for p, ch in pairs:
    R, t = rel(p, ch)
    print(f"\n{p} -> {ch}")
    print("  rel t(mm)=", np.round(t*1000,1), " det", round(np.linalg.det(R),3))
    print("  rel R=\n", np.round(R,3))
# 世界坐标链末端
print("\n世界坐标:")
for lk in ["DiPan1_1","JiXieBiDiZuo_1","DaBi2_2_2","DaBi2_1_1","XiaoBi_1_1","XiaoBi_2","SiZhouGuDing_3","SiZhouBi_2","WuZhouGuDing_1","ZDT_X28_L32Motor_STEP_1"]:
    if lk in W:
        print(f"  {lk:<28} t=({W[lk][0,3]:+.3f},{W[lk][1,3]:+.3f},{W[lk][2,3]:+.3f})")
