# -*- coding: utf-8 -*-
# 把底盘板面法向(世界 [-0.18,0.97,-0.15]) 转到 MuJoCo +Z(0,0,1)，并落地居中
import os, json, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__))
g=json.load(open(os.path.join(HERE,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
T=np.array([np.asarray(c['world'],float).reshape(4,4)[:3,3] for c in g['components']])

n=np.array([-0.18,0.97,-0.15]); n=n/np.linalg.norm(n)
up=np.array([0,0,1.0])
# 求 R 使 R n = up
v=np.cross(n,up); c=np.dot(n,up)
if np.linalg.norm(v)<1e-6:
    R=np.eye(3) if c>0 else np.diag([1,-1,-1])
else:
    vx=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
    R=np.eye(3)+vx+vx@vx*((1-c)/(np.linalg.norm(v)**2))
print("R n ->", np.round(R@n,3))
Tr=(R@T.T).T; lo,hi=Tr.min(0),Tr.max(0); cen=(lo+hi)/2
trans=np.array([-cen[0],-cen[1],-lo[2]])
print("转正后 z 范围", round(lo[2],3), round(hi[2],3), "平移", np.round(trans,3))

def rot2quat(R):
    tr=R.trace()
    if tr>0:
        w=(1+tr)**0.5/2; x=(R[2,1]-R[1,2])/4/w; y=(R[0,2]-R[2,0])/4/w; z=(R[1,0]-R[0,1])/4/w
    else:
        i=np.argmax([R[0,0],R[1,1],R[2,2]]); w,x,y,z=0,0,0,0
        if i==0:
            w=(R[2,1]-R[1,2])/2; x=(1+R[0,0]-R[1,1]-R[2,2])**0.5/2; y=(R[1,0]+R[0,1])/2/x; z=(R[2,0]+R[0,2])/2/x
        elif i==1:
            w=(R[0,2]-R[2,0])/2; y=(1+R[1,1]-R[0,0]-R[2,2])**0.5/2; x=(R[1,0]+R[0,1])/2/y; z=(R[2,1]+R[1,2])/2/y
        else:
            w=(R[1,0]-R[0,1])/2; z=(1+R[2,2]-R[0,0]-R[1,1])**0.5/2; x=(R[2,0]+R[0,2])/2/z; y=(R[2,1]+R[1,2])/2/z
    return np.array([w,x,y,z])
q=rot2quat(R); print("quat wxyz",np.round(q,4))

src=open(os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang.xml'),encoding='utf-8').read()
root=f'<body name="root_fix" pos="{trans[0]:.4f} {trans[1]:.4f} {trans[2]:.4f}" quat="{q[0]:.5f} {q[1]:.5f} {q[2]:.5f} {q[3]:.5f}">'
src2=src.replace('<body name="base_link" pos="0 0 0">', root+'\n    <body name="base_link" pos="0 0 0">')
src2=src2.replace('</worldbody>','  </body>\n</worldbody>')
out=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_fix.xml')
open(out,'w',encoding='utf-8').write(src2); print("written",out)
