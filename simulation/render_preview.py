# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "CheLiang.xml")
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
m.vis.global_.offwidth = 1280
m.vis.global_.offheight = 960

body_xpos = d.xpos[1:]
center = body_xpos.mean(axis=0)
extent = (body_xpos.max(0) - body_xpos.min(0)).max()
from PIL import Image
for name, az, el in [("front", 0, -15), ("side", 90, -15), ("top", 0, 89), ("iso", 45, -20)]:
    r = mujoco.Renderer(m, height=720, width=960)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = center; cam.distance = extent * 3.2
    cam.azimuth = az; cam.elevation = el
    r.update_scene(d, camera=cam)
    Image.fromarray(r.render()).save(os.path.join(HERE, f"preview_{name}.png"))
    print("saved", name)
print("center", np.round(center,3), "extent", round(extent,3))
