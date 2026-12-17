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
for nm in ['大臂2_1-1','大臂2_2-2','小臂_1-1','小臂-2','四轴臂2-1','四轴臂-2','五轴固定-1','机械臂底座-1']:
    c=[x for x in g['components'] if x['name']==nm]
    if not c: print(nm,'MISSING'); continue
    c=c[0]; M=np.array(c['world']).reshape(4,4)
    for f in stl(c)[:1]:
        m=trimesh.load(os.path.join(STL,f)); ext=m.extents
        long=int(np.argmax(ext)); thin=int(np.argmin(ext))
        print(f"{nm[:14]:<14} ext={np.round(ext,4).tolist()} longAxis={long} thinAxis={thin} longWorld={np.round(M[:3,long],2).tolist()}")
