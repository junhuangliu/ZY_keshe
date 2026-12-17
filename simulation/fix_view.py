# -*- coding: utf-8 -*-
import os, re, numpy as np, mujoco, pickle
HERE=os.path.dirname(os.path.abspath(__file__))
SRC=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_static.xml')
DST=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_view.xml')
s=open(SRC,encoding='utf-8').read()

# load model to read world bbox of mesh vertices
m=mujoco.MjModel.from_xml_path(SRC); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
zs=[]; xs=[]; ys=[]
for b in range(m.nbody):
    for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b]):
        mid=m.geom_dataid[g]
        if mid<0: continue
        base=m.mesh_vertadr[mid]; num=m.mesh_vertnum[mid]
        v=m.mesh_vert[base:base+num]; R=d.xmat[b].reshape(3,3)
        vw=(R@v.T).T+d.xpos[b]
        xs.append(vw[:,0]); ys.append(vw[:,1]); zs.append(vw[:,2])
xs=np.concatenate(xs); ys=np.concatenate(ys); zs=np.concatenate(zs)
print('orig bbox x',round(xs.min(),3),round(xs.max(),3),'y',round(ys.min(),3),round(ys.max(),3),'z',round(zs.min(),3),round(zs.max(),3))

# root transform currently
root_re=re.search(r'<body name="root_fix" pos="([^"]+)" quat="([^"]+)"',s)
pos=np.array([float(x) for x in root_re.group(1).split()])
# ground: lift so min z -> 0; center xy
lift=-zs.min()
shift=np.array([-(xs.min()+xs.max())/2, -(ys.min()+ys.max())/2, lift])
newpos=pos+shift
print('root old',np.round(pos,3),'shift',np.round(shift,3),'new',np.round(newpos,3))
newpos_s=' '.join(f'{x:.6f}' for x in newpos)
s2=s.replace(root_re.group(0), f'<body name="root_fix" pos="{newpos_s}" quat="{root_re.group(2)}"')
open(DST,'w',encoding='utf-8').write(s2)
# verify
m2=mujoco.MjModel.from_xml_path(DST); d2=mujoco.MjData(m2); mujoco.mj_forward(m2,d2)
zs2=[]
for b in range(m2.nbody):
    for g in range(m2.body_geomadr[b],m2.body_geomadr[b]+m2.body_geomnum[b]):
        mid=m2.geom_dataid[g]
        if mid<0: continue
        base=m2.mesh_vertadr[mid]; num=m2.mesh_vertnum[mid]
        v=m2.mesh_vert[base:base+num]; R=d2.xmat[b].reshape(3,3)
        vw=(R@v.T).T+d2.xpos[b]; zs2.append(vw[:,2])
zs2=np.concatenate(zs2)
print('new z min/max',round(zs2.min(),3),round(zs2.max(),3))
