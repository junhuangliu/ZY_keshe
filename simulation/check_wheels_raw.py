# -*- coding: utf-8 -*-
import json, os, numpy as np, trimesh
SIM=r'D:\ProgramData\git_program\ZY_keshe\simulation'
g=json.load(open(os.path.join(SIM,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
STL=os.path.join(SIM,'sw_graph','CheLiang_mjcf','mjcf','assets')
import re,glob
pool={}
for f in os.listdir(STL):
    m=re.match(r'(.+?)_\d+\.stl$',f); pool.setdefault(m.group(1) if m else f[:-4],[]).append(f)
for c in g['components']:
    ln=c['link_name']
    st=pool.get(ln) or pool.get(re.sub(r'_2$','',ln)) or []
    if 'MaiLun' in ln:
        M=np.array(c['world'],float).reshape(4,4)
        print('===',c['name'],ln)
        for f in st:
            m=trimesh.load(os.path.join(STL,f)); v=np.array(m.vertices)
            vw=(M[:3,:3]@v.T).T+M[:3,3]
            print('  ',f,'localR=',np.round(M[:3,:3],2).tolist(),'zworld',np.round(vw[:,2].min(),3),np.round(vw[:,2].max(),3),'centroid',np.round(M[:3,3],3))
