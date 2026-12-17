# -*- coding: utf-8 -*-
# 用网格顶点真实世界包围盒算落地平移：整车抬到 z>=0，XY 归中；根姿态沿用放平旋转
import os, json, numpy as np, re, trimesh, glob
HERE=os.path.dirname(os.path.abspath(__file__))
g=json.load(open(os.path.join(HERE,'sw_graph','CheLiang','graph.json'),encoding='utf-8'))
assets=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','assets')

# 1) 放平旋转 R（板法向 -> +Z）
n=np.array([-0.18,0.972,-0.149]); n=n/np.linalg.norm(n); up=np.array([0,0,1.0])
def rot_for(src,dst):
    v=np.cross(src,dst); c=np.dot(src,dst)
    if np.linalg.norm(v)<1e-6: return np.eye(3) if c>0 else np.diag([1,-1,-1])
    vx=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
    return np.eye(3)+vx+vx@vx*((1-c)/np.linalg.norm(v)**2)
R=rot_for(n,up)

# 2) 收集每个零件网格顶点，变到世界系，再施加 R，取整体包围盒
allv=[]
for c in g['components']:
    lk=c['link_name']; M=np.asarray(c['world'],float).reshape(4,4)
    fs=sorted(glob.glob(os.path.join(assets,lk+'*.stl')))
    if not fs: continue
    m=trimesh.load(fs[0])
    vw=(M[:3,:3]@m.vertices.T).T + M[:3,3]      # 本地顶点 -> 世界
    vr=(R@vw.T).T
    allv.append(vr)
allv=np.vstack(allv)
lo,hi=allv.min(0),allv.max(0); cen=(lo+hi)/2
trans=np.array([-cen[0],-cen[1],-lo[2]])
print("旋转后顶点包围盒 z", round(lo[2],3), round(hi[2],3), "平移", np.round(trans,3))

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
q=quat(R)

src=open(os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang.xml'),encoding='utf-8').read()
root=f'<body name="root_fix" pos="{trans[0]:.4f} {trans[1]:.4f} {trans[2]:.4f}" quat="{q[0]:.5f} {q[1]:.5f} {q[2]:.5f} {q[3]:.5f}">'
s=src.replace('<body name="base_link" pos="0 0 0">', root+'\n    <body name="base_link" pos="0 0 0">')
s=s.replace('</worldbody>','  </body>\n</worldbody>')
s=re.sub(r'<joint\b[^>]*/>','',s); s=re.sub(r'<keyframe>.*?</keyframe>','',s,flags=re.S); s=re.sub(r'<actuator>.*?</actuator>','',s,flags=re.S)
out=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_ground.xml')
open(out,'w',encoding='utf-8').write(s); print("written",out)
