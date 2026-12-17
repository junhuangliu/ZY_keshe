# -*- coding: utf-8 -*-
# 把底盘板翻面（法向朝下 -> 朝上），整车落地并归中到原点附近
import os, json, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__))
g=json.load(open(os.path.join(HERE,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
T=np.array([np.asarray(c['world'],float).reshape(4,4)[:3,3] for c in g['components']])

# 底盘板法向(世界) = [-0.18,0.972,-0.149]，归一
n=np.array([-0.18,0.972,-0.149]); n=n/np.linalg.norm(n)
up=np.array([0,0,1.0])
# 当前 n 朝上(近似 +Y 竖直)。要翻面：先把 n 转到 -Z(板底朝下的反面)，再绕 Z 翻转 180° 使板正面朝上
# 思路：目标让板的“安装臂面”朝上。先用 R1 把 n 对齐到 +Z（板放平）；若当前图是背面朝天，
# 再补一个绕 Z 180° 翻转把板翻面。下面生成两种候选，渲染对比。
def rot_for(src, dst):
    v=np.cross(src,dst); c=np.dot(src,dst)
    if np.linalg.norm(v)<1e-6:
        return np.eye(3) if c>0 else np.diag([1,-1,-1])
    vx=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
    return np.eye(3)+vx+vx@vx*((1-c)/np.linalg.norm(v)**2)

R1=rot_for(n, up)                 # 放平
Rz180=np.array([[-1,0,0],[0,-1,0],[0,0,1]])  # 绕竖直轴翻 180
for tag,R in [("level",R1),("flip",Rz180@R1)]:
    Tr=(R@T.T).T; lo,hi=Tr.min(0),Tr.max(0); cen=(lo+hi)/2
    trans=np.array([-cen[0],-cen[1],-lo[2]])
    print(tag, "z范围", round(lo[2],3), round(hi[2],3), "平移", np.round(trans,3))
