# -*- coding: utf-8 -*-
import mujoco, numpy as np, os

XML = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5.xml"
m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

print("nbody", m.nbody, "njnt", m.njnt, "nq", m.nq, "nv", m.nv, "nmesh", m.nmesh)
print("body names / parent / xpos:")
for b in range(m.nbody):
    name = m.body(b).name if hasattr(m.body(b), "name") else ""
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    par = m.body_parentid[b]
    xpos = d.xpos[b]
    print(f"  {b:2d} par={par:2d} q={m.body_jntnum[b]}  {nm:38s} x={np.round(xpos,3)}")

# joints
print("\njoints:")
for j in range(m.njnt):
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
    typ = m.jnt_type[j]
    ax = m.jnt_axis[j]
    print(f"  {j:2d} type={typ} axis={np.round(ax,2)} {nm}")

# world bbox
print("\nworld bbox:")
allpos = []
for b in range(m.nbody):
    allpos.append(d.xpos[b])
allpos = np.array(allpos)
print("  x", allpos[:,0].min().round(3), allpos[:,0].max().round(3))
print("  y", allpos[:,1].min().round(3), allpos[:,1].max().round(3))
print("  z", allpos[:,2].min().round(3), allpos[:,2].max().round(3))
