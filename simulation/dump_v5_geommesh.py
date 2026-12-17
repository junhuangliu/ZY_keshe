import mujoco, numpy as np, json, os
xml = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_static.xml"
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
# mesh names
mesh_names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, i) for i in range(m.nmesh)]
for g in range(m.ngeom):
    mid = m.geom_dataid[g]
    if mid < 0:
        continue
    b = m.geom_bodyid[g]
    bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    mname = mesh_names[mid]
    print(f"geom {g:3d} body={bname:34s} mesh={mname:30s} xpos={np.round(d.geom_xpos[g],3)}")
