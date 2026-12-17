# -*- coding: utf-8 -*-
"""world2 模型套摆正 quat，落地归中。"""
import os, re, numpy as np, mujoco
HERE=os.path.dirname(os.path.abspath(__file__))
SRC=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_world2.xml')
DST=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_world2_settle.xml')
FIX_QUAT="0.65180 0.74566 0.13837 0.00000"

s=open(SRC,encoding='utf-8').read()
s=re.sub(r'(<worldbody>\s*<light[^>]*/>\s*<geom name="floor"[^>]*/>)',
         r'\1\n    <body name="root_fix" pos="0 0 0" quat="'+FIX_QUAT+'">', s, count=1)
s=s.replace('</worldbody>', '    </body>\n  </worldbody>',1)
open(DST,'w',encoding='utf-8').write(s)

m=mujoco.MjModel.from_xml_path(DST); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
def bbox(mm,dd):
    xs=[];ys=[];zs=[]
    for b in range(mm.nbody):
        for gg in range(mm.body_geomadr[b],mm.body_geomadr[b]+mm.body_geomnum[b]):
            mid=int(mm.geom_dataid[gg])
            if mid<0: continue
            a=mm.mesh_vertadr[mid];n=mm.mesh_vertnum[mid];v=mm.mesh_vert[a:a+n]
            R=dd.xmat[b].reshape(3,3);vw=(R@v.T).T+dd.xpos[b]
            xs.append(vw[:,0]);ys.append(vw[:,1]);zs.append(vw[:,2])
    return np.concatenate(xs),np.concatenate(ys),np.concatenate(zs)
xs,ys,zs=bbox(m,d)
print('posed bbox x',round(xs.min(),3),round(xs.max(),3),'y',round(ys.min(),3),round(ys.max(),3),'z',round(zs.min(),3),round(zs.max(),3))
shift=np.array([-(xs.min()+xs.max())/2,-(ys.min()+ys.max())/2,-zs.min()])
newpos=' '.join(f'{x:.6f}' for x in shift)
s=s.replace('<body name="root_fix" pos="0 0 0" quat="'+FIX_QUAT+'"',
            f'<body name="root_fix" pos="{newpos}" quat="{FIX_QUAT}"')
open(DST,'w',encoding='utf-8').write(s)
m2=mujoco.MjModel.from_xml_path(DST);d2=mujoco.MjData(m2);mujoco.mj_forward(m2,d2)
xs,ys,zs=bbox(m2,d2)
print('FINAL nbody',m2.nbody,'nmesh',m2.nmesh,'ngeom',m2.ngeom,'z',round(zs.min(),3),round(zs.max(),3))
