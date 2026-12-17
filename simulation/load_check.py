# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "CheLiang.xml")
print("loading", xml)
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
print("nbody", m.nbody, "njnt", m.njnt, "nmesh", m.nmesh, "ngeom", m.ngeom)
print("--- joints ---")
for j in range(m.njnt):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
    jtype = m.jnt_type[j]
    axis = m.jnt_axis[j]
    qpos0 = m.qpos0[m.jnt_qposadr[j]]
    print(f"{name:<34} type={jtype} axis={np.round(axis,2)} qpos0={qpos0:.3f}")
print("--- bodies ---")
for b in range(m.nbody):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    print(f"b{b:<3} {name:<34} xpos={np.round(d.xpos[b],3)}")
