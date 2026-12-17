# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
import mujoco.viewer as viewer
from PIL import Image
HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "CheLiang_fix.xml")
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
m.vis.global_.offwidth=1280; m.vis.global_.offheight=960
body=d.xpos[1:]; center=body.mean(0); extent=(body.max(0)-body.min(0)).max()
print("转正后 z 范围", round(d.xpos[:,2].min(),3), round(d.xpos[:,2].max(),3))
for name,az,el in [("fix_iso",45,-20),("fix_front",0,-15),("fix_top",0,89),("fix_side",90,-15)]:
    r=mujoco.Renderer(m,height=720,width=960); cam=mujoco.MjvCamera()
    cam.lookat[:]=center; cam.distance=extent*3.2; cam.azimuth=az; cam.elevation=el
    r.update_scene(d,camera=cam); Image.fromarray(r.render()).save(os.path.join(HERE,f"{name}.png"))
    print("saved",name)
