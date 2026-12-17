# -*- coding: utf-8 -*-
import os, mujoco, numpy as np
from mujoco import viewer
HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "CheLiang.xml")
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
# 离线渲染帧缓冲
m.vis.global_.offwidth = 1280
m.vis.global_.offheight = 960

# 包围盒中心用于摆相机
body_xpos = d.xpos[1:]
center = body_xpos.mean(axis=0)
extent = (body_xpos.max(0) - body_xpos.min(0)).max()

def render(view_id, cam_pos, look, out, elevation=0):
    r = mujoco.Renderer(m, height=600, width=800)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = look
    cam.distance = extent * 3.0
    cam.azimuth = view_id[0]; cam.elevation = view_id[1]
    cam.pos[:] = cam_pos
    r.update_scene(d, camera=cam)
    img = r.render()
    mujoco.util.write_png(out, img) if hasattr(mujoco.util, "write_png") else None
    from PIL import Image
    Image.fromarray(img).save(out)
    print("saved", out)

look = center
for name, az, el in [("front", 0, -15), ("side", 90, -15), ("top", 0, 89), ("iso", 45, -20)]:
    r = mujoco.Renderer(m, height=600, width=800)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = look; cam.distance = extent * 3.2
    cam.azimuth = az; cam.elevation = el
    r.update_scene(d, camera=cam)
    img = r.render()
    from PIL import Image
    Image.fromarray(img).save(os.path.join(HERE, f"mj2_static_{name}.png"))
    print("saved", name, "extent", round(extent,3), "center", np.round(look,3))
