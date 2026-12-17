# -*- coding: utf-8 -*-
import os, json, numpy as np, trimesh, glob
HERE=os.path.dirname(os.path.abspath(__file__))
g=json.load(open(os.path.join(HERE,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
assets=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','assets')
for c in g['components']:
    if c['name']=='底盘1-1':
        lk=c['link_name']; M=np.asarray(c['world'],float).reshape(4,4)
        fs=sorted(glob.glob(os.path.join(assets,lk+'*.stl')))
        m=trimesh.load(fs[0])
        # 板厚方向=本地Y；分别统计 Y 最小值面 / 最大值面的法向在世界系
        v=m.vertices
        ymin=v[:,1].min(); ymax=v[:,1].max()
        print("本地 Y 范围", round(ymin*1000,1), round(ymax*1000,1))
        # 本地 +Y 轴、-Y 轴在世界系
        Ry=M[:3,:3]
        print("世界 +Y(板厚+) =", np.round(Ry[:,1],3))
        print("世界 -Y(板厚-) =", np.round(-Ry[:,1],3))
        # 板面法向候选：用最大平面
        fn=m.face_normals; area=m.area_faces
        big=np.argsort(area)[-200:]
        n=fn[big].mean(0); n=n/np.linalg.norm(n)
        print("主平面法向(本地)", np.round(n,3), "世界", np.round(Ry@n,3))
        print("世界平移", np.round(M[:3,3],3))
