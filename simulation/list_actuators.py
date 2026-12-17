# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "CheLiang.xml")
m = mujoco.MjModel.from_xml_path(xml)
print("nact", m.nu)
for a in range(m.nu):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)
    jid = m.actuator_trnid[a, 0]
    jname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, jid)
    print(f"act{a:<2} {name:<40} jnt={jname}")
# qpos 维度
print("nq", m.nq, "nv", m.nv)
