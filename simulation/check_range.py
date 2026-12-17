# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "CheLiang.xml")
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
for j in range(m.njnt):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
    lo = m.jnt_range[j, 0]; hi = m.jnt_range[j, 1]
    b = m.jnt_bodyid[j]
    bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    print(f"j{j:<2} {name[:38]:<38} range=[{lo:.2f},{hi:.2f}] body={bn}")
# 全局最低 z（落地点）
z = d.xpos[:, 2]
print("min z", z.min().round(3), "max z", z.max().round(3))
print("body0 xpos", np.round(d.xpos[0],3), "body1 xpos", np.round(d.xpos[1],3))
