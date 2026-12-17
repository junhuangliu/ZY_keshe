# -*- coding: utf-8 -*-
# 生成两个候选根姿态：level(仅放平) / flip(放平+绕Z翻180)，落地归中，供渲染对比
import os, json, numpy as np, re
HERE=os.path.dirname(os.path.abspath(__file__))
g=json.load(open(os.path.join(HERE,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
T=np.array([np.asarray(c['world'],float).reshape(4,4)[:3,3] for c in g['components']])
n=np.array([-0.18,0.972,-0.149]); n=n/np.linalg.norm(n); up=np.array([0,0,1.0])
def rot_for(src,dst):
    v=np.cross(src,dst); c=np.dot(src,dst)
    if np.linalg.norm(v)<1e-6: return np.eye(3) if c>0 else np.diag([1,-1,-1])
    vx=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
    return np.eye(3)+vx+vx@vx*((1-c)/np.linalg.norm(v)**2)
R1=rot_for(n,up); Rz=np.array([[-1,0,0],[0,-1,0],[0,0,1]])
def quat(R):
    tr=R.trace()
    if tr>0:
        w=(1+tr)**0.5/2; x=(R[2,1]-R[1,2])/4/w; y=(R[0,2]-R[2,0])/4/w; z=(R[1,0]-R[0,1])/4/w
    else:
        i=np.argmax([R[0,0],R[1,1],R[2,2]]); w=x=y=z=0
        if i==0:
            w=(R[2,1]-R[1,2])/2; x=(1+R[0,0]-R[1,1]-R[2,2])**0.5/2; y=(R[1,0]+R[0,1])/2/x; z=(R[2,0]+R[0,2])/2/x
        elif i==1:
            w=(R[0,2]-R[2,0])/2; y=(1+R[1,1]-R[0,0]-R[2,2])**0.5/2; x=(R[1,0]+R[0,1])/2/y; z=(R[2,1]+R[1,2])/2/y
        else:
            w=(R[1,0]-R[0,1])/2; z=(1+R[2,2]-R[0,0]-R[1,1])**0.5/2; x=(R[2,0]+R[0,2])/2/z; y=(R[2,1]+R[1,2])/2/z
    return np.array([w,x,y,z])

src=open(os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang.xml'),encoding='utf-8').read()
for tag,R in [("level",R1),("flip",Rz@R1)]:
    Tr=(R@T.T).T; lo,hi=Tr.min(0),Tr.max(0); cen=(lo+hi)/2
    trans=np.array([-cen[0],-cen[1],-lo[2]]); q=quat(R)
    root=f'<body name="root_fix" pos="{trans[0]:.4f} {trans[1]:.4f} {trans[2]:.4f}" quat="{q[0]:.5f} {q[1]:.5f} {q[2]:.5f} {q[3]:.5f}">'
    s=src.replace('<body name="base_link" pos="0 0 0">', root+'\n    <body name="base_link" pos="0 0 0">')
    s=s.replace('</worldbody>','  </body>\n</worldbody>')
    # 去掉关节/keyframe 保持静态
    s=re.sub(r'<joint\b[^>]*/>','',s)
    s=re.sub(r'<keyframe>.*?</keyframe>','',s,flags=re.S)
    s=re.sub(r'<actuator>.*?</actuator>','',s,flags=re.S)
    out=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf',f'CheLiang_{tag}.xml')
    open(out,'w',encoding='utf-8').write(s); print("written",tag,np.round(trans,3),np.round(q,3))
