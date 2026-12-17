# -*- coding: utf-8 -*-
import sys, os, numpy as np, trimesh, glob, json
HERE=os.path.dirname(os.path.abspath(__file__))
SW_DIR=r'D:\program\solidworks\SOLIDWORKS'; sys.path.insert(0,SW_DIR)
import clr; clr.AddReference(os.path.join(SW_DIR,'SolidWorks.Interop.sldworks.dll'))
import SolidWorks.Interop.sldworks as sw
g=json.load(open(os.path.join(HERE,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
by={c['name']:c for c in g['components']}
assets=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','assets')

a=sw.SldWorks(); d=sw.IModelDoc2(a.ActiveDoc); asm=sw.IAssemblyDoc(d)
co=[sw.IComponent2(r) for r in asm.GetComponents(True) if '底盘1' in sw.IComponent2(r).Name2][0]

# 底盘板 mesh 本地法向 Y
f=sorted(glob.glob(os.path.join(assets,'DiPan1_1*.stl')))[0]
m=trimesh.load(f)
# 用面积加权面法向找最大平面方向
face_n=m.face_normals
areas=m.area_faces
# 按轴聚类：找与各轴最对齐的法向
for axis,nm in enumerate(['X','Y','Z']):
    w=(np.abs(face_n[:,axis])*areas).sum()
    print(f'面法向对齐 {nm}: {w:.1f}')
# 取面积最大平面的法向
order=np.argsort(areas)[-50:]
n=face_n[order].mean(0); n=n/np.linalg.norm(n)
print('主平面法向(本地)', np.round(n,3))

# 读底盘配合里平面实体的法向（世界系）
mates=co.GetMates()
for mi,mraw in enumerate(mates):
    mate=sw.IMate2(mraw)
    cnt=mate.GetMateEntityCount()
    for i in range(cnt):
        me=mate.MateEntity(i); ent=me.Reference
        try:
            surf=ent.GetSurface()
            # 平面法向
            try:
                pn=surf.PlaneNormal
                print(f'mate{mi} ent{i} 平面法向(世界)={np.round(list(pn),3)}')
            except Exception:
                pass
        except Exception:
            pass
