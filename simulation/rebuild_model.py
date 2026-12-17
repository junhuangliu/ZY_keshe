# -*- coding: utf-8 -*-
import json, os, re, glob, pickle
import numpy as np, trimesh
from scipy.spatial.transform import Rotation as R

SIM=r'D:\ProgramData\git_program\ZY_keshe\simulation'
GRAPH=os.path.join(SIM,'sw_graph','CheLiang','graph.json')
STL=os.path.join(SIM,'sw_graph','CheLiang_mjcf','mjcf','assets')
GROUPS=os.path.join(SIM,'tree_groups.json')
OUT=os.path.join(SIM,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_rebuilt.xml')

groups=json.load(open(GROUPS,encoding='utf-8'))
graph=json.load(open(GRAPH,encoding='utf-8'))
comp={c['name']:c for c in graph['components']}

pool={}
for f in os.listdir(STL):
    m=re.match(r'(.+?)_\d+\.stl$',f)
    pool.setdefault(m.group(1) if m else f[:-4],[]).append(f)

def stl_files(c):
    ln=c['link_name']
    if ln in pool: return sorted(pool[ln]), ln
    alt=re.sub(r'_2$','',ln)
    if alt in pool: return sorted(pool[alt]), alt
    # duplicate part: link_name suffix -2 maps to prefix "_1_2"
    alt2=re.sub(r'_(\d+)$', r'_1_\1', ln)
    if alt2 in pool: return sorted(pool[alt2]), alt2
    mf=os.path.basename(c['mesh_file']).replace('.3dxml','')
    if mf in pool: return sorted(pool[mf]), mf
    return [], None

order=['底盘','中轴转盘','大臂','小臂','桡关节','腕关节','顶部法兰轴']
items=[]; unmatched=[]
for grp in order:
    for nm in groups[grp]:
        c=comp.get(nm)
        if not c: unmatched.append(('missing',nm)); continue
        st,pref=stl_files(c)
        if not st: unmatched.append(('nostl',nm)); continue
        M=np.array(c['world'],float).reshape(4,4)
        items.append((grp,nm,c['link_name'],M,st))

# chassis normal: local Y is plate thickness (extents X=0.288,Y=0.088,Z=0.340)
ch=[x for x in items if x[1]=='底盘1-1'][0]
Mc=ch[3]; n=Mc[:3,1]; n=n/np.linalg.norm(n)
z=np.array([0,0,1.0]); v=np.cross(n,z); c=np.dot(n,z)
if np.linalg.norm(v)<1e-6:
    R1=np.eye(3) if c>0 else R.from_euler('x',180,degrees=True).as_matrix()
else:
    K=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
    R1=np.eye(3)+K+K@K*((1-c)/(1-c*c))

# apply R1, bbox
allv=[]; trans=[]
for grp,nm,ln,M,stls in items:
    vv=[]
    for f in stls:
        m=trimesh.load(os.path.join(STL,f)); v=np.array(m.vertices)
        vw=(M[:3,:3]@v.T).T+M[:3,3]; vv.append(vw)
    vv=np.vstack(vv); allv.append((R1@vv.T).T)
    M2=M.copy(); M2[:3,:3]=R1@M[:3,:3]; M2[:3,3]=R1@M[:3,3]
    trans.append((grp,nm,ln,M2,stls))
allv=np.vstack(allv); mn=allv.min(0); mx=allv.max(0)
shift=np.array([-(mn[0]+mx[0])/2,-(mn[1]+mx[1])/2,-mn[2]])

# final transforms
final=[]
for grp,nm,ln,M2,stls in trans:
    M3=M2.copy(); M3[:3,3]=M2[:3,3]+shift
    final.append((grp,nm,ln,M3,stls))
fv=[]
for grp,nm,ln,M3,stls in final:
    for f in stls:
        m=trimesh.load(os.path.join(STL,f)); v=np.array(m.vertices)
        fv.append((M3[:3,:3]@v.T).T+M3[:3,3])
fv=np.vstack(fv)
print('final bbox min',np.round(fv.min(0),3),'max',np.round(fv.max(0),3))
print('unmatched',unmatched)

# ---- write MJCF: world-fixed bodies, each mesh geom at its own world pose ----
def quat(M):
    return R.from_matrix(M[:3,:3]).as_quat()[[3,0,1,2]]

# chassis color white; group colors
color_by={
 '底盘':'0.72 0.72 0.76 1','中轴转盘':'0.55 0.62 0.72 1','大臂':'0.85 0.62 0.45 1',
 '小臂':'0.5 0.78 0.6 1','桡关节':'0.7 0.55 0.75 1','腕关节':'0.6 0.65 0.8 1','顶部法兰轴':'0.8 0.8 0.5 1'}
lines=[]
lines.append('<mujoco model="CheLiang_rebuilt">')
lines.append('  <compiler angle="radian" autolimits="true"/>')
lines.append('  <option gravity="0 0 -9.81"/>')
lines.append('  <default>')
lines.append('    <geom condim="3" friction="1 0.1 0.1"/>')
lines.append('  </default>')
lines.append('  <visual>')
lines.append('    <global offwidth="1280" offheight="960"/>')
lines.append('    <quality shadowsize="2048"/>')
lines.append('  </visual>')
lines.append('  <asset>')
mesh_ids=[]
for grp,nm,ln,M3,stls in final:
    for f in stls:
        mesh_ids.append((ln,f))
for i,(ln,f) in enumerate(mesh_ids):
    lines.append(f'    <mesh name="m{i}" file="assets/{f}"/>')
lines.append('  </asset>')
lines.append('  <worldbody>')
lines.append('    <light directional="true" diffuse="0.8 0.8 0.8" specular="0.3 0.3 0.3" pos="0 0 5" dir="0 0 -1"/>')
lines.append('    <geom name="floor" type="plane" size="3 3 0.1" pos="0 0 0" rgba="0.85 0.85 0.85 1"/>')

midx=0
# group -> body container
grp_body={}
for grp in order:
    lines.append(f'    <body name="grp_{grp}" pos="0 0 0" quat="1 0 0 0">')
    grp_body[grp]=lines[-1]
for grp,nm,ln,M3,stls in final:
    q=quat(M3); p=M3[:3,3]
    qs=' '.join(f'{x:.6f}' for x in q)
    ps=' '.join(f'{x:.6f}' for x in p)
    col=color_by[grp]
    lines.append(f'      <body name="{ln}" pos="{ps}" quat="{qs}">')
    for f in stls:
        lines.append(f'        <geom name="{ln}_{midx}" type="mesh" mesh="m{midx}" pos="0 0 0" quat="1 0 0 0" group="2" rgba="{col}"/>')
        midx+=1
    lines.append('      </body>')
for grp in order:
    lines.append('    </body>')
lines.append('  </worldbody>')
lines.append('</mujoco>')

open(OUT,'w',encoding='utf-8').write('\n'.join(lines))
print('written',OUT,'meshes',midx)
pickle.dump(final,open(os.path.join(SIM,'_rebuild_items.pkl'),'wb'))
