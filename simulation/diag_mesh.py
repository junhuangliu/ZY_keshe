# -*- coding: utf-8 -*-
import os, json, numpy as np, trimesh, glob
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
# graph 主件世界坐标
def world_of(name):
    for c in g["components"]:
        if c["name"]==name:
            return c["link_name"], np.asarray(c["world"],float).reshape(4,4)
    return None,None

# 找底盘1-1 对应 mesh：在 xml 里查 mesh 名
import re
xml=open(os.path.join(HERE,"sw_graph","CheLiang_mjcf","mjcf","CheLiang.xml"),encoding="utf-8").read()
for c in g["components"]:
    if c["name"] in ("底盘1-1","大臂2_1-1","小臂_1-1"):
        lk=c["link_name"]
        # 找 mesh 文件名前缀
        files=[os.path.basename(f) for f in glob.glob(os.path.join(HERE,"sw_graph","CheLiang_mjcf","mjcf","assets",lk+"*.stl"))]
        print(c["name"], lk, "world t=", np.round(np.asarray(c["world"],float).reshape(4,4)[:3,3],3), "meshes:", files[:3])

# 读一个大臂 mesh，看顶点在本地坐标系的范围
f=glob.glob(os.path.join(HERE,"sw_graph","CheLiang_mjcf","mjcf","assets","DaBi2_1_1*.stl"))
if f:
    m=trimesh.load(f[0])
    print("\nmesh",os.path.basename(f[0]),"本地范围 min",np.round(m.vertices.min(0),3),"max",np.round(m.vertices.max(0),3))
