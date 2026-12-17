# -*- coding: utf-8 -*-
import os, mujoco, numpy as np, imageio
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_drop.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m)
m.vis.global_.offwidth=480; m.vis.global_.offheight=360
rend=mujoco.Renderer(m,360,270)
# 落地后静止状态
for i in range(2000): mujoco.mj_step(m,d)
cam=mujoco.MjvCamera(); cam.lookat[:]=[0,0,0.15]; cam.distance=1.5; cam.azimuth=180; cam.elevation=-15
rend.update_scene(d,camera=cam); imageio.imwrite(os.path.join(HERE,'drop_back.png'),rend.render())
cam.azimuth=135; cam.elevation=-20
rend.update_scene(d,camera=cam); imageio.imwrite(os.path.join(HERE,'drop_iso.png'),rend.render())
zs=[]
for b in range(m.nbody):
    for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b]):
        mid=m.geom_dataid[g]
        if mid<0: continue
        base=m.mesh_vertadr[mid]; num=m.mesh_vertnum[mid]
        v=m.mesh_vert[base:base+num]; R=d.xmat[b].reshape(3,3)
        vw=(R@v.T).T+d.xpos[b]; zs.append(vw[:,2])
zs=np.concatenate(zs)
print('rest mesh z min/max',round(zs.min(),3),round(zs.max(),3),'body z',round(d.qpos[2],3))
