# -*- coding: utf-8 -*-
import json, os, numpy as np, trimesh, re, collections, imageio
from scipy.spatial.transform import Rotation as R
SIM=r'D:\ProgramData\git_program\ZY_keshe\simulation'
graph=json.load(open(os.path.join(SIM,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
groups=json.load(open(os.path.join(SIM,'tree_groups.json'),encoding='utf-8'))
STL=os.path.join(SIM,'sw_graph','CheLiang_mjcf','mjcf','assets')
comp={c['name']:c for c in graph['components']}
pool=collections.defaultdict(list)
for f in os.listdir(STL):
    m=re.match(r'(.+?)_\d+\.stl$',f); pool[m.group(1) if m else f[:-4]].append(f)
def stl(c):
    ln=c['link_name']
    for k in (ln, re.sub(r'_2$','',ln), re.sub(r'_(\d+)$',r'_1_\1',ln)):
        if k in pool: return sorted(pool[k])
    return []
order=['底盘','中轴转盘','大臂','小臂','桡关节','腕关节','顶部法兰轴']
items=[]
for grp in order:
    for nm in groups[grp]:
        c=comp[nm]; M=np.array(c['world'],float).reshape(4,4)
        items.append((grp,nm,c['link_name'],M,stl(c)))

def rot_align(n,z):
    n=n/np.linalg.norm(n); v=np.cross(n,z); cc=np.dot(n,z)
    if np.linalg.norm(v)<1e-6:
        return np.eye(3) if cc>0 else R.from_euler('x',180,degrees=True).as_matrix()
    K=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
    return np.eye(3)+K+K@K*((1-cc)/(1-cc*cc))

ch=[x for x in items if x[1]=='底盘1-1'][0]; Mc=ch[3]
import mujoco
for ax in range(3):
    R1=rot_align(Mc[:3,ax],np.array([0,0,1.0]))
    # transform all, ground+center
    allv=[]; trans=[]
    for grp,nm,ln,M,stls in items:
        vv=[]
        for f in stls:
            m=trimesh.load(os.path.join(STL,f)); v=np.array(m.vertices)
            vw=(M[:3,:3]@v.T).T+M[:3,3]; vv.append(vw)
        if not vv: continue
        vv=np.vstack(vv); allv.append((R1@vv.T).T)
        M2=M.copy(); M2[:3,:3]=R1@M[:3,:3]; M2[:3,3]=R1@M[:3,3]
        trans.append((grp,nm,ln,M2,stls))
    allv=np.vstack(allv); mn=allv.min(0); mx=allv.max(0)
    shift=np.array([-(mn[0]+mx[0])/2,-(mn[1]+mx[1])/2,-mn[2]])
    # build tiny mjcf inline
    head=['<mujoco><compiler angle="radian" meshdir="assets"/>',
          '<visual><global offwidth="720" offheight="720"/></visual>',
          '<worldbody>',
           '<light directional="true" diffuse="0.8 0.8 0.8" pos="0 0 5" dir="0 0 -1"/>',
           '<geom name="floor" type="plane" size="3 3 0.1" rgba="0.85 0.85 0.85 1"/>']
    asset=['<asset>']
    mi=0
    for grp,nm,ln,M2,stls in trans:
        for f in stls:
            asset.append(f'<mesh name="mm{mi}" file="{f}"/>'); mi+=1
    asset.append('</asset>')
    body=[]
    geom_idx=0
    for grp,nm,ln,M2,stls in trans:
        M3=M2.copy(); M3[:3,3]=M2[:3,3]+shift
        q=R.from_matrix(M3[:3,:3]).as_quat()[[3,0,1,2]]; p=M3[:3,3]
        qs=' '.join(f'{x:.4f}' for x in q); ps=' '.join(f'{x:.4f}' for x in p)
        body.append(f'<body name="{ln}" pos="{ps}" quat="{qs}">')
        for f in stls:
            body.append(f'<geom name="g{geom_idx}" type="mesh" mesh="mm{geom_idx}" pos="0 0 0" quat="1 0 0 0"/>'); geom_idx+=1
        body.append('</body>')
    body.append('</worldbody>')
    xml='\n'.join(head[:1]+asset+head[1:]+body+['</mujoco>'])
    # write temp xml next to assets so relative file=assets/... resolves
    tmpdir=os.path.join(SIM,'sw_graph','CheLiang_mjcf','mjcf')
    tmp=os.path.join(tmpdir,f'_probe{ax}.xml')
    open(tmp,'w',encoding='utf-8').write(xml)
    m=mujoco.MjModel.from_xml_path(tmp); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
    rend=mujoco.Renderer(m,720,720)
    cam=mujoco.MjvCamera(); cam.lookat[:]=[0,0,0.15]; cam.distance=1.4; cam.azimuth=135; cam.elevation=-20
    rend.update_scene(d,camera=cam)
    imageio.imwrite(os.path.join(SIM,f'probe_axis{ax}.png'),rend.render())
    print('saved probe_axis',ax,'bbox',np.round(allv.min(0),3),np.round(allv.max(0),3))
