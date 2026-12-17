# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
from PIL import Image
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_ground.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
print("geom 中心 z min/max", round(d.geom_xpos[:,2].min(),3), round(d.geom_xpos[:,2].max(),3))
m.vis.global_.offwidth=1000; m.vis.global_.offheight=800
body=d.xpos[1:]; center=body.mean(0); extent=(body.max(0)-body.min(0)).max()
for nm,az,el in [("g_iso",45,-20),("g_side",90,-15),("g_top",0,89)]:
    r=mujoco.Renderer(m,height=600,width=800); cam=mujoco.MjvCamera()
    cam.lookat[:]=center; cam.distance=extent*2.5; cam.azimuth=az; cam.elevation=el
    r.update_scene(d,camera=cam); Image.fromarray(r.render()).save(os.path.join(HERE,f"{nm}.png"))
print("center",np.round(center,3))
