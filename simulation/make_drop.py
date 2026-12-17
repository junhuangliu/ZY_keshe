# -*- coding: utf-8 -*-
import os, re, numpy as np, mujoco
HERE=os.path.dirname(os.path.abspath(__file__))
MJ=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf')
SRC=os.path.join(MJ,'CheLiang.xml')
DST=os.path.join(MJ,'CheLiang_drop.xml')
s=open(SRC,encoding='utf-8').read()

# 1) 在 base_link 内加 freejoint，让整车成为可下落刚体
s=s.replace('<body name="base_link" pos="0 0 0">',
            '<body name="base_link" pos="0 0 0">\n      <freejoint name="root"/>')

# 2) 去掉 position 执行器（自然落地，不主动控关节）
s=re.sub(r'\s*<position[^>]*/>', '', s)
s=re.sub(r'\s*<actuator>\s*</actuator>', '', s)

# 3) 去掉 keyframe（qpos 长度会变）
s=re.sub(r'\s*<keyframe>.*?</keyframe>', '', s, flags=re.S)

# 4) 起步抬到 z=0.6，悬空自然落下
s=s.replace('<body name="base_link" pos="0 0 0">',
            '<body name="base_link" pos="0 0 0.6">')

open(DST,'w',encoding='utf-8').write(s)
m=mujoco.MjModel.from_xml_path(DST); d=mujoco.MjData(m)
print('njnt',m.njnt,'nq',m.nq,'nbody',m.nbody,'nv',m.nv)
mujoco.mj_forward(m,d)
# 跑物理观察
import time
bad=0
for i in range(2000):
    mujoco.mj_step(m,d)
    if not np.isfinite(d.qpos).all() or not np.isfinite(d.qacc).all():
        bad=i; print('NaN at step',i); break
print('after 2000 steps: qpos z=',round(d.qpos[2],3),'finite=',np.isfinite(d.qpos).all(),'bad',bad)
# 各 body 最低点
zs=[]
for b in range(m.nbody):
    for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b]):
        mid=m.geom_dataid[g]
        if mid<0: continue
        base=m.mesh_vertadr[mid]; num=m.mesh_vertnum[mid]
        v=m.mesh_vert[base:base+num]; R=d.xmat[b].reshape(3,3)
        vw=(R@v.T).T+d.xpos[b]; zs.append(vw[:,2])
zs=np.concatenate(zs)
print('final mesh z min/max',round(zs.min(),3),round(zs.max(),3))
