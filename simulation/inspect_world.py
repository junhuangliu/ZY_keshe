# -*- coding: utf-8 -*-
import os, json, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
for c in g["components"]:
    w = np.asarray(c["world"], float)
    R = w[:9].reshape(3,3)
    t = w[9:12]
    # 基向量：列
    print(f"{c['link_name'][:26]:<26} m={c['sw_mass']:.3f} t=({t[0]:+.3f},{t[1]:+.3f},{t[2]:+.3f})")
print("\n--- 选几个组件看 R 列（本地轴在世界系方向） ---")
for lk in ["DiPan1_1","DaBi2_1_1","XiaoBi_2","SiZhouBi_2","WuZhouGuDing_1","ZDT_X28_L32Motor_STEP_1","JiXieBiDiZuo_1"]:
    for c in g["components"]:
        if c["link_name"]==lk:
            w=np.asarray(c["world"],float); R=w[:9].reshape(3,3)
            print(f"\n{lk}")
            for col,name in enumerate(["X","Y","Z"]):
                print(f"  {name}={np.round(R[:,col],3)}")
