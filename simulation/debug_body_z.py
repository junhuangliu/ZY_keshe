# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_ground.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
# 每个 body：xpos + 其 mesh 顶点世界包围盒 z
for b in range(m.nbody):
    nm=mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,b) or ""
    zs=[]
    for g_ in range(m.body_geomadr[b], m.body_geomadr[b]+m.body_geomnum[b]):
        mid=m.geom_dataid[g_]
        if mid<0: continue
        base=m.mesh_vertadr[mid]; num=m.mesh_vertnum[mid]
        vv=m.mesh_vert[base:base+num]
        R=d.xmat[b].reshape(3,3); vw=(R@vv.T).T+d.xpos[b]
        zs.append(vw[:,2])
    if zs:
        zs=np.concatenate(zs)
        print(f"b{b:<2} {nm[:26]:<26} x={d.xpos[b,0]:.3f} y={d.xpos[b,1]:.3f} z={d.xpos[b,2]:.3f}  meshZ[{zs.min():.3f},{zs.max():.3f}]")
