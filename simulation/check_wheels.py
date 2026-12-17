# -*- coding: utf-8 -*-
import json, os, numpy as np, trimesh, pickle
SIM=r'D:\ProgramData\git_program\ZY_keshe\simulation'
items=pickle.load(open(os.path.join(SIM,'_rebuild_items.pkl'),'rb'))
STL=os.path.join(SIM,'sw_graph','CheLiang_mjcf','mjcf','assets')
# wheel z centers & chassis
for grp,nm,ln,M3,stls in items:
    p=M3[:3,3]
    if 'MaiLun' in ln or 'DiPan' in nm or 'TXCE' in ln or 'JiaLiChuang' in ln:
        # wheel lowest vertex
        zs=[]
        for f in stls:
            m=trimesh.load(os.path.join(STL,f)); v=np.array(m.vertices)
            vw=(M3[:3,:3]@v.T).T+M3[:3,3]; zs.append(vw[:,2])
        zs=np.concatenate(zs)
        print(f"{nm[:22]:<22} {ln[:30]:<30} p={np.round(p,3)} zmin={zs.min():.3f} zmax={zs.max():.3f}")
