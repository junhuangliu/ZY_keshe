# -*- coding: utf-8 -*-
"""Offline render the rebuilt v5 model: iso / front / top, settle on ground."""
import os, sys, multiprocessing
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

    # recenter camera on model bbox
    lo, hi = d.geom_xpos.min(0), d.geom_xpos.max(0)
    center = (lo + hi) / 2
    center[2] = (lo[2] + hi[2]) / 2
    radius = float(np.linalg.norm(hi - lo)) * 1.15

    views = {
        "iso":  dict(azimuth=135, elevation=-25),
        "front": dict(azimuth=90, elevation=-5),
        "top":   dict(azimuth=0, elevation=-90),
    }
    for name, v in views.items():
        cam = mujoco.MjvCamera()
        cam.lookat = center
        cam.distance = radius
        cam.azimuth = v["azimuth"]
        cam.elevation = v["elevation"]
        ren.update_scene(d, camera=cam)
        img = ren.render()
        Image.fromarray(img).save(os.path.join(OUT, f"{name}.png"))
        print("wrote", name)

    # save world bbox
    print("bbox lo", np.round(lo, 3), "hi", np.round(hi, 3))

if __name__ == "__main__":
    multiprocessing.freeze_support()
    main()
