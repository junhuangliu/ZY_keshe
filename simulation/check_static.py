# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_static.xml')
m=mujoco.MjModel.from_xml_path(xml)
d=mujoco.MjData(m); mujoco.mj_forward(m,d)
print("nbody",m.nbody,"ngeom",m.ngeom,"nmesh",m.nmesh,"njnt",m.njnt)
for b in range(m.nbody):
    nm=mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,b)
    print(f"b{b} {nm} xpos={np.round(d.xpos[b],3)} ngeom={m.body_geomnum[b]}")
# 几何可见性 group
print("geom group 分布:", np.bincount(m.geom_group, minlength=4))
