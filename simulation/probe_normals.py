# -*- coding: utf-8 -*-
import json, os, numpy as np, trimesh, re, collections, pickle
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

# candidate normals: chassis local axes
ch=[x for x in items if x[1]=='底盘1-1'][0]; Mc=ch[3]
for ax in range(3):
    n=Mc[:3,ax]; n=n/np.linalg.norm(n)
    # align to +Z
    z=np.array([0,0,1.0]); v=np.cross(n,z); cc=np.dot(n,z)
    if np.linalg.norm(v)<1e-6:
        R1=np.eye(3) if cc>0 else R.from_euler('x',180,degrees=True).as_matrix()
    else:
        K=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
        R1=np.eye(3)+K+K@K*((1-cc)/(1-cc*cc))
    # transformed chassis z range
    vv=[]
    for f in ch[4]:
        m=trimesh.load(os.path.join(STL,f)); v=np.array(m.vertices)
        vw=(Mc[:3,:3]@v.T).T+Mc[:3,3]; vv.append(vw)
    vv=np.vstack(vv); vv=(R1@vv.T).T
    print(f'localAxis {ax}: normal={np.round(n,2).tolist()} chassis z after = [{vv[:,2].min():.3f},{vv[:,2].max():.3f}] thickness={np.ptp(vv[:,2]):.3f}')
