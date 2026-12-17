import mujoco, numpy as np, os
xml = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_static.xml"
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
# body ids
for i in range(m.nbody):
    name = mujoco.mj_id2name(m, 1, i)  # objtype 1 = body in this build? fallback
print("--- via body names from XML parse fallback ---")
# dump xpos
for i in range(m.nbody):
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i)
    print(i, "parent=", m.body_parentid[i], nm, "xpos=", np.round(d.xpos[i], 4))
