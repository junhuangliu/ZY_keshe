# -*- coding: utf-8 -*-
import os, mujoco, numpy as np, imageio
HERE=os.path.dirname(os.path.abspath(__file__))
xml=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_view.xml')
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
m.vis.global_.offwidth=640; m.vis.global_.offheight=480
rend=mujoco.Renderer(m,480,360)
def shot(az,el,dist,out):
    cam=mujoco.MjvCamera(); cam.lookat[:]=[0,0,0.18]; cam.distance=dist; cam.azimuth=az; cam.elevation=el
    rend.update_scene(d,camera=cam); imageio.imwrite(os.path.join(HERE,out),rend.render())
shot(135,-20,1.4,'view_iso.png')
shot(0,-15,1.4,'view_front.png')
shot(180,-15,1.4,'view_back.png')
shot(0,89,1.4,'view_top.png')
print('ok')
