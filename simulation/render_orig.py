# -*- coding: utf-8 -*-
import mujoco, os, numpy as np, imageio
mj=r'D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_mjcf\mjcf'
for tag in ['CheLiang.xml','CheLiang_fix.xml','CheLiang_static.xml']:
    p=os.path.join(mj,tag)
    try:
        m=mujoco.MjModel.from_xml_path(p); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
        m.vis.global_.offwidth=640; m.vis.global_.offheight=480
        rend=mujoco.Renderer(m,480,360)
        zs=[]
        for b in range(m.nbody):
            for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b]):
                mid=m.geom_dataid[g]
                if mid<0: continue
                base=m.mesh_vertadr[mid]; num=m.mesh_vertnum[mid]
                v=m.mesh_vert[base:base+num]; R=d.xmat[b].reshape(3,3)
                vw=(R@v.T).T+d.xpos[b]; zs.append(vw[:,2])
        zs=np.concatenate(zs)
        cam=mujoco.MjvCamera(); cam.lookat[:]=[0,0,0.2]; cam.distance=1.6; cam.azimuth=135; cam.elevation=-20
        rend.update_scene(d,camera=cam)
        out=os.path.join(r'D:\ProgramData\git_program\ZY_keshe\simulation','orig_'+tag.split('.')[0]+'.png')
        imageio.imwrite(out,rend.render())
        print(tag,'nbody',m.nbody,'njnt',m.njnt,'z',round(zs.min(),3),round(zs.max(),3),'->',os.path.basename(out))
    except Exception as e:
        print(tag,'ERR',str(e)[:100])
