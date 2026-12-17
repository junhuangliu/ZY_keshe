# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
W = {c["link_name"]: np.asarray(c["world"],float).reshape(4,4) for c in g["components"]}
# 候选臂主干
chain = ["DiPan1_1","JiXieBiDiZuo_1","DaBi2_2_2","DaBi2_1_1","XiaoBi_1_1","XiaoBi_2","SiZhouGuDing_3","SiZhouBi_2","WuZhouGuDing_1","ZDT_X28_L32Motor_STEP_1"]
print("世界链距离（相邻 mm）:")
for a,b in zip(chain,chain[1:]):
    d=np.linalg.norm((W[b][:3,3]-W[a][:3,3])*1000)
    print(f"  {a:<26} -> {b:<26} {d:.1f}")
print("\n所有配合边的世界轴点/方向（臂关键词）:")
KW=["大臂","小臂","四轴","DM-J4340","五轴","底座","JianSuQi","XiaoBi","DaBi","SiZhou","WuZhou","FaLand","S3M","angular"]
for e in g["edges"]:
    txt=e["a"]+e["b"]
    if e.get("axis_point"):
        ap=np.array(e["axis_point"]); ad=np.array(e["axis_dir"])
        print(f"  {e['a'][:22]:<22} - {e['b'][:22]:<22} pt={np.round(ap,3)} dir={np.round(ad,3)}")
