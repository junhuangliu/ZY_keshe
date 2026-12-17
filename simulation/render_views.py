# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
from PIL import Image
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_static.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
m.vis.global_.offwidth=1280; m.vis.global_.offheight=960
body=d.xpos[1:]; center=body.mean(0); extent=(body.max(0)-body.min(0)).max()
for name,az,el in [("v_front",0,-15),("v_back",180,-15),("v_left",-90,-15),("v_right",90,-15),("v_top",0,89)]:
    r=mujoco.Renderer(m,height=720,width=960); cam=mujoco.MjvCamera()
    cam.lookat[:]=center; cam.distance=extent*2.5; cam.azimuth=az; cam.elevation=el
    r.update_scene(d,camera=cam); Image.fromarray(r.render()).save(os.path.join(HERE,f"{name}.png"))
print("done center", np.round(center,3))
