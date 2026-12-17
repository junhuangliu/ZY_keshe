# -*- coding: utf-8 -*-
import os, re, numpy as np, mujoco
HERE=os.path.dirname(os.path.abspath(__file__))
MJ=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf')
SRC=os.path.join(MJ,'CheLiang_view.xml')   # 摆正、贴地、归中的静态模型
DST=os.path.join(MJ,'CheLiang_settle.xml')
s=open(SRC,encoding='utf-8').read()

# 1) 找 root_fix 现有 pos/quat（整车摆正姿态）
m0=mujoco.MjModel.from_xml_path(SRC); d0=mujoco.MjData(m0); mujoco.mj_forward(m0,d0)
# 计算 mesh 世界包围盒，确认贴地
zs=[]; xs=[]; ys=[]
for b in range(m0.nbody):
    for g in range(m0.body_geomadr[b],m0.body_geomadr[b]+m0.body_geomnum[b]):
        mid=m0.geom_dataid[g]
        if mid<0: continue
        base=m0.mesh_vertadr[mid]; num=m0.mesh_vertnum[mid]
        v=m0.mesh_vert[base:base+num]; R=d0.xmat[b].reshape(3,3)
        vw=(R@v.T).T+d0.xpos[b]
        zs.append(vw[:,2]); xs.append(vw[:,0]); ys.append(vw[:,1])
xs=np.concatenate(xs); ys=np.concatenate(ys); zs=np.concatenate(zs)
print('view bbox z',round(zs.min(),3),round(zs.max(),3),'x',round(xs.min(),3),round(xs.max(),3),'y',round(ys.min(),3),round(ys.max(),3))

root_re=re.search(r'<body name="root_fix" pos="([^"]+)" quat="([^"]+)"',s)
pos=np.array([float(x) for x in root_re.group(1).split()])
quat=root_re.group(2)
print('root pos',np.round(pos,3),'quat',quat)

# 2) 给 root_fix 加 freejoint；保留摆正姿态作为初始静止位姿
s=s.replace(root_re.group(0),
    f'<body name="root_fix" pos="{" ".join(f"{x:.6f}" for x in pos)}" quat="{quat}">\n      <freejoint name="root"/>')

# 3) 去掉执行器与 keyframe（静态摆正，不主动控关节）
s=re.sub(r'\s*<position[^>]*/>', '', s)
s=re.sub(r'\s*<actuator>\s*</actuator>', '', s)
s=re.sub(r'\s*<keyframe>.*?</keyframe>', '', s, flags=re.S)

open(DST,'w',encoding='utf-8').write(s)
m=mujoco.MjModel.from_xml_path(DST); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
print('njnt',m.njnt,'nq',m.nq,'nbody',m.nbody)
# 跑物理：保持摆正姿态贴地，看是否稳定
for i in range(2000):
    mujoco.mj_step(m,d)
    if not np.isfinite(d.qpos).all():
        print('NaN at',i); break
print('after 2000: root z=',round(d.qpos[2],3),'finite=',np.isfinite(d.qpos).all())
zs2=[]
for b in range(m.nbody):
    for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b]):
        mid=m.geom_dataid[g]
        if mid<0: continue
        base=m.mesh_vertadr[mid]; num=m.mesh_vertnum[mid]
        v=m.mesh_vert[base:base+num]; R=d.xmat[b].reshape(3,3)
        vw=(R@v.T).T+d.xpos[b]; zs2.append(vw[:,2])
zs2=np.concatenate(zs2)
print('rest mesh z min/max',round(zs2.min(),3),round(zs2.max(),3))
