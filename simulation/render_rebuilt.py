# -*- coding: utf-8 -*-
import os, mujoco, numpy as np, imageio
SIM=r'D:\ProgramData\git_program\ZY_keshe\simulation'
xml=os.path.join(SIM,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_rebuilt.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
print('nbody',m.nbody,'nmesh',m.nmesh,'ngeom',m.ngeom)
# world z per body
zs=[]
for b in range(m.nbody):
    for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b]):
        mid=m.geom_dataid[g]
        if mid<0: continue
        base=m.mesh_vertadr[mid]; num=m.mesh_vertnum[mid]
        v=m.mesh_vert[base:base+num]
        R=d.xmat[b].reshape(3,3); vw=(R@v.T).T+d.xpos[b]
        zs.append(vw[:,2])
zs=np.concatenate(zs)
print('mesh world z min/max',round(zs.min(),3),round(zs.max(),3))
# render iso/side/top
rend=mujoco.Renderer(m,960,1280)
def shot(azim,elev,dist,out):
    mujoco.mj_forward(m,d)
    cam=mujoco.MjvCamera()
    cam.lookat[:]=[0,0,0.15]; cam.distance=dist; cam.azimuth=azim; cam.elevation=elev
    rend.update_scene(d,camera=cam)
    imageio.imwrite(os.path.join(SIM,out),rend.render())
    print('saved',out)
shot(135,-20,1.6,'rb_iso.png')
shot(90,0,1.6,'rb_side.png')
shot(0,89.9,1.6,'rb_top.png')
