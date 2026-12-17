# -*- coding: utf-8 -*-
import os, re, numpy as np, mujoco
HERE=os.path.dirname(os.path.abspath(__file__))
NEW=os.path.join(HERE,'sw_graph','CheLiang_v2','CheLiang_mjcf','mjcf','CheLiang.xml')
DST=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_settle.xml')

s=open(NEW,encoding='utf-8').read()

# 1) 去关节 / 执行器 / keyframe（静态摆正，先不接物理关节）
s=re.sub(r'\s*<joint[^>]*/>', '', s)
s=re.sub(r'\s*<position[^>]*/>', '', s)
s=re.sub(r'\s*<actuator>\s*</actuator>', '', s)
s=re.sub(r'\s*<keyframe>.*?</keyframe>', '', s, flags=re.S)

# 2) 复用早先已认可的摆正姿态：在 base_link 外套一层 root_fix，继承旧版 quat
#    旧版摆正旋转 quat（0.65180 0.74566 0.13837 0），之后按网格真实 bbox 平移落地归中
FIX_QUAT="0.65180 0.74566 0.13837 0.00000"
# 给 base_link 的闭合 </body> 补一层 root_fix 闭合：定位 base_link 起点行，其闭合处再加一个 </body>
s=s.replace('<body name="base_link" pos="0 0 0">',
            f'<body name="root_fix" pos="0 0 0" quat="{FIX_QUAT}">\n        <body name="base_link" pos="0 0 0">',1)
# base_link 是顶层唯一直接子级，其块结束即 worldbody 前；在第一个 "\n    </body>\n  </worldbody>" 前补闭合
s=s.replace('</body>\n  </worldbody>', '</body>\n      </body>\n  </worldbody>',1)

# 临时落盘算 bbox
open(DST,'w',encoding='utf-8').write(s)
m=mujoco.MjModel.from_xml_path(DST); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
def bbox(mm,dd):
    xs=[];ys=[];zs=[]
    for b in range(mm.nbody):
        for g in range(mm.body_geomadr[b],mm.body_geomadr[b]+mm.body_geomnum[b]):
            mid=mm.geom_dataid[g]
            if mid<0: continue
            a=mm.mesh_vertadr[mid]; n=mm.mesh_vertnum[mid]
            v=mm.mesh_vert[a:a+n]; R=dd.xmat[b].reshape(3,3)
            vw=(R@v.T).T+dd.xpos[b]
            xs.append(vw[:,0]);ys.append(vw[:,1]);zs.append(vw[:,2])
    return np.concatenate(xs),np.concatenate(ys),np.concatenate(zs)
xs,ys,zs=bbox(m,d)
print('posed bbox x',round(xs.min(),3),round(xs.max(),3),'y',round(ys.min(),3),round(ys.max(),3),'z',round(zs.min(),3),round(zs.max(),3))

shift=np.array([-(xs.min()+xs.max())/2, -(ys.min()+ys.max())/2, -zs.min()])
print('shift',np.round(shift,3))
newpos=' '.join(f'{x:.6f}' for x in shift)
s=s.replace('<body name="root_fix" pos="0 0 0" quat="'+FIX_QUAT+'"',
            f'<body name="root_fix" pos="{newpos}" quat="{FIX_QUAT}"')
open(DST,'w',encoding='utf-8').write(s)

m2=mujoco.MjModel.from_xml_path(DST); d2=mujoco.MjData(m2); mujoco.mj_forward(m2,d2)
xs,ys,zs=bbox(m2,d2)
print('FINAL nbody',m2.nbody,'nmesh',m2.nmesh,'njnt',m2.njnt,'z',round(zs.min(),3),round(zs.max(),3))
