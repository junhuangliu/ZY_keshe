# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
from PIL import Image
HERE=os.path.dirname(os.path.abspath(__file__))
for tag in ["level","flip"]:
    xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf',f'CheLiang_{tag}.xml')
    m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
    m.vis.global_.offwidth=1000; m.vis.global_.offheight=800
    body=d.xpos[1:]; center=body.mean(0); extent=(body.max(0)-body.min(0)).max()
    for nm,az,el in [("iso",45,-20),("side",90,-15),("top",0,89)]:
        r=mujoco.Renderer(m,height=600,width=800); cam=mujoco.MjvCamera()
        cam.lookat[:]=center; cam.distance=extent*2.5; cam.azimuth=az; cam.elevation=el
        r.update_scene(d,camera=cam); Image.fromarray(r.render()).save(os.path.join(HERE,f"cand_{tag}_{nm}.png"))
    print(tag,"z",round(d.xpos[:,2].min(),3),round(d.xpos[:,2].max(),3))
