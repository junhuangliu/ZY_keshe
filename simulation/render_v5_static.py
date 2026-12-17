# -*- coding: utf-8 -*-
import os, mujoco, numpy as np, glfw
HERE = os.path.dirname(os.path.abspath(__file__))
XML = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_static.xml"
OUT = os.path.join(HERE, "v5_static")
os.makedirs(OUT, exist_ok=True)

W, H = 900, 700
m = mujoco.MjModel.from_xml_path(XML)
# enlarge offscreen framebuffer
m.vis.global_.offwidth = W
m.vis.global_.offheight = H
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

# center
pos = np.array([d.xpos[b] for b in range(m.nbody)])
center = (pos.min(0) + pos.max(0)) / 2
center[2] = (pos[:,2].min() + pos[:,2].max()) / 2
print("center", center)

glfw.init()
r = mujoco.Renderer(m, width=W, height=H)

def cam(pos, lookat, azimuth=0, elevation=-20, distance=0.7):
    c = mujoco.MjvCamera()
    c.distance = distance
    c.azimuth = azimuth
    c.elevation = elevation
    c.lookat = lookat
    c.position = pos
    return c

views = {
    "iso.png":   dict(azimuth=120, elevation=-25, distance=0.75),
    "front.png": dict(azimuth=0,   elevation=-5,  distance=0.7),
    "top.png":   dict(azimuth=0,   elevation=-89, distance=0.6),
}
for fn, kw in views.items():
    c = mujoco.MjvCamera()
    c.distance = kw["distance"]; c.azimuth = kw["azimuth"]; c.elevation = kw["elevation"]
    c.lookat = center
    r.update_scene(d, c)
    img = r.render()
    import imageio.v2 as imageio
    imageio.imwrite(os.path.join(OUT, fn), img)
    print("saved", fn)
glfw.terminate()
