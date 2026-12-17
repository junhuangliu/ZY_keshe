# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_ground.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
# 用 geom 世界坐标（含网格）看最低 z
gmin=1e9; gmax=-1e9
for g_ in range(m.ngeom):
    c=d.geom_xpos[g_,2]
    gmin=min(gmin,c); gmax=max(gmax,c)
print("geom 中心 z min/max", round(gmin,3), round(gmax,3))
# 轮子 geom 范围
for g_ in range(m.ngeom):
    nm=mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_GEOM,g_) or ""
    if "MaiLun" in nm:
        print(" ", nm[:30], "z", round(d.geom_xpos[g_,2],3))
