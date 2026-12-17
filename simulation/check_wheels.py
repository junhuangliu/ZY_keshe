# -*- coding: utf-8 -*-
import os, json, numpy as np, mujoco
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_level.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
# 按 body 名找麦轮/底盘，看世界 z
for b in range(m.nbody):
    nm=mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,b) or ""
    if any(k in nm for k in ["MaiLun","DiPan","JiaLiChuang","TXCE"]):
        print(f"{nm[:30]:<30} z={d.xpos[b,2]:.3f} x={d.xpos[b,0]:.3f} y={d.xpos[b,1]:.3f}")
print("整车 z min/max", round(d.xpos[:,2].min(),3), round(d.xpos[:,2].max(),3))
