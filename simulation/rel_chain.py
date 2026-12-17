# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
W = {}
for c in g["components"]:
    a = np.asarray(c["world"], float)
    r = a[:9]; t = a[9:12]
    R = np.array([[r[0],r[3],r[6]],[r[1],r[4],r[7]],[r[2],r[5],r[8]]])
    M = np.eye(4); M[:3,:3]=R; M[:3,3]=t
    W[c["link_name"]] = M

def rel(p, ch):
    Mp, Mc = W[p], W[ch]
    R = np.linalg.inv(Mp[:3,:3]) @ Mc[:3,:3]
    t = np.linalg.inv(Mp[:3,:3]) @ (Mc[:3,3]-Mp[:3,3])
    return R, t

# 候选链（CAD 名 -> link_name）
pairs = [
 ("底盘 DiPan1_1", "JiXieBiDiZuo_1"),
 ("底座-大臂 DaBi2_2_2", "DaBi2_1_1"),
 ("大臂-小臂 DaBi2_1_1", "XiaoBi_1_1"),
 ("小臂-小臂2 XiaoBi_1_1", "XiaoBi_2"),
 ("小臂2-四轴固定 XiaoBi_2", "SiZhouGuDing_3"),
 ("四轴固定-四轴臂 SiZhouGuDing_3", "SiZhouBi_2"),
 ("四轴臂-五轴固定 SiZhouBi_2", "WuZhouGuDing_1"),
 ("五轴固定-五轴电机 WuZhouGuDing_1", "ZDT_X28_L32Motor_STEP_1"),
]
by = {c["link_name"]: c["name"] for c in g["components"]}
for label, ch in pairs:
    # 找父
    print("\n===", label)
# 用 world 直接算相邻候选：底座相对底盘
for p, ch in [("DiPan1_1","JiXieBiDiZuo_1"),("DaBi2_2_2","DaBi2_1_1"),
              ("DaBi2_1_1","XiaoBi_1_1"),("XiaoBi_1_1","XiaoBi_2"),
              ("XiaoBi_2","SiZhouGuDing_3"),("SiZhouGuDing_3","SiZhouBi_2"),
              ("SiZhouBi_2","WuZhouGuDing_1"),("WuZhouGuDing_1","ZDT_X28_L32Motor_STEP_1")]:
    if p not in W or ch not in W:
        print("missing", p, ch); continue
    R, t = rel(p, ch)
    print(f"\n{p} -> {ch}")
    print("  rel t(mm)=", np.round(t*1000,1))
    print("  rel R=\n", np.round(R,3))
