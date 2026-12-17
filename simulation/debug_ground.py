# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_ground.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
for b in range(m.nbody):
    nm=mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,b) or ""
    if any(k in nm for k in ["root","base_link","MaiLun","DiPan"]):
        print(f"b{b} {nm[:28]:<28} x={d.xpos[b,0]:.3f} y={d.xpos[b,1]:.3f} z={d.xpos[b,2]:.3f}")
