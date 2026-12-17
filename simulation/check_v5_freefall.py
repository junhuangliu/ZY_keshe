# -*- coding: utf-8 -*-
"""Freefall check: drop the settle model from its current pose, step physics,
report resting bbox / z and any NaN/NaN qacc. Save frames at start and rest.
"""
import os, multiprocessing
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
XML = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_settle.xml"
OUT = os.path.join(HERE, "v5_chain")

def main():
    import mujoco
    os.makedirs(OUT, exist_ok=True)
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)

    m.vis.global_.offwidth = 1280
    m.vis.global_.offheight = 960
    ren = mujoco.Renderer(m, width=1280, height=960)

    lo, hi = d.geom_xpos.min(0), d.geom_xpos.max(0)
    center = (lo + hi) / 2
    radius = float(np.linalg.norm(hi - lo)) * 1.15
    cam = mujoco.MjvCamera()
    cam.lookat = center; cam.distance = radius; cam.azimuth = 135; cam.elevation = -25

    def snap(name):
        ren.update_scene(d, camera=cam)
        img = ren.render()
        Image.fromarray(img).save(os.path.join(OUT, name))

    snap("drop_start.png")

    bad = False
    for step in range(4000):
        mujoco.mj_step(m, d)
        if not np.all(np.isfinite(d.qacc)) or not np.all(np.isfinite(d.qvel)):
            bad = True
            print("NON-FINITE at step", step)
            break

    mujoco.mj_forward(m, d)
    lo, hi = d.geom_xpos.min(0), d.geom_xpos.max(0)
    print("finite:", not bad)
    print("rest bbox", np.round(lo, 3), np.round(hi, 3))
    print("qpos", np.round(d.qpos, 3))
    snap("drop_rest.png")

if __name__ == "__main__":
    multiprocessing.freeze_support()
    main()
