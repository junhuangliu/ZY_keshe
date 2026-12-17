# -*- coding: utf-8 -*-
import json, os, numpy as np, trimesh, re, collections
SIM=r'D:\ProgramData\git_program\ZY_keshe\simulation'
g=json.load(open(os.path.join(SIM,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
STL=os.path.join(SIM,'sw_graph','CheLiang_mjcf','mjcf','assets')
pool=collections.defaultdict(list)
for f in os.listdir(STL):
    m=re.match(r'(.+?)_\d+\.stl$',f); pool[m.group(1) if m else f[:-4]].append(f)
def stl(c):
    ln=c['link_name']
    for k in (ln, re.sub(r'_2$','',ln), re.sub(r'_(\d+)$',r'_1_\1',ln)):
        if k in pool: return sorted(pool[k])
    return []
# chassis plate local extents -> which local axis is thickness
ch=[c for c in g['components'] if c['name']=='底盘1-1'][0]
for f in stl(ch):
    m=trimesh.load(os.path.join(STL,f)); print('chassis',f,'extent',np.round(m.extents,4).tolist())
# arm main beams: local extents
for nm in ['大臂2_1-1','小臂_1-1','四轴臂2-1','五轴固定-1']:
    c=[x for x in g['components'] if x['name']==nm]
    if not c: continue
    c=c[0]
    for f in stl(c)[:1]:
        m=trimesh.load(os.path.join(STL,f)); print(nm,'extent',np.round(m.extents,4).tolist())
