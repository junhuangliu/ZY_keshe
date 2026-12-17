# -*- coding: utf-8 -*-
import os, mujoco, numpy as np, imageio
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_settle.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m)
m.vis.global_.offwidth=360; m.vis.global_.offheight=270
rend=mujoco.Renderer(m,270,200)
for i in range(2000): mujoco.mj_step(m,d)
def shot(az,el,out):
    cam=mujoco.MjvCamera(); cam.lookat[:]=[0,0,0.15]; cam.distance=1.5; cam.azimuth=az; cam.elevation=el
    rend.update_scene(d,camera=cam); imageio.imwrite(os.path.join(HERE,out),rend.render())
shot(180,-15,'settle_back.png')
shot(135,-20,'settle_iso.png')
shot(0,89,'settle_top.png')
print('ok root z',round(d.qpos[2],3))
