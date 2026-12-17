# -*- coding: utf-8 -*-
import os, json, numpy as np, trimesh, glob, csv
HERE=os.path.dirname(os.path.abspath(__file__))
g=json.load(open(os.path.join(HERE,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
by={c['name']:c for c in g['components']}
assets=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','assets')
rows=[]
for c in g['components']:
    lk=c['link_name']
    fs=sorted(glob.glob(os.path.join(assets,lk+'*.stl')))
    if not fs: continue
    m=trimesh.load(fs[0]); ext=m.extents*1000
    M=np.asarray(c['world'],float).reshape(4,4)
    # 最薄轴
    thin=['X','Y','Z'][np.argmin(ext)]
    n=M[:3,:3]@np.eye(3)[np.argmin(ext)]
    rows.append((c['name'], round(ext[0],1),round(ext[1],1),round(ext[2],1), thin, np.round(n,2)))
rows.sort(key=lambda r:r[0])
w=csv.writer(open(os.path.join(HERE,'mesh_extents.csv'),'w',encoding='utf-8-sig',newline=''))
w.writerow(['零件','x(mm)','y(mm)','z(mm)','最薄轴','世界法向'])
for r in rows: w.writerow([r[0],r[1],r[2],r[3],r[4],f'{r[5]}'])
for r in rows:
    print(f'{r[0][:28]:<28} {r[1]:6.1f} {r[2]:6.1f} {r[3]:6.1f} 薄={r[4]} 法向={r[5]}')
