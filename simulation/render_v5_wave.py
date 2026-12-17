# -*- coding: utf-8 -*-
"""Drive a signed wave on each arm joint and capture frames to verify the arm folds
about its real shaft axis (not the default world Z). Saves a contact sheet.
"""
import os, multiprocessing
import numpy as np
from PIL import Image

XML = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_settle.xml"
OUT = r"D:\ProgramData\git_program\ZY_keshe\simulation\v5_chain"

def main():
    import mujoco
    os.makedirs(OUT, exist_ok=True)
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    m.vis.global_.offwidth = 960
    m.vis.global_.offheight = 720
    ren = mujoco.Renderer(m, width=960, height=720)
    lo, hi = d.geom_xpos.min(0), d.geom_xpos.max(0)
    center = (lo + hi) / 2
    radius = float(np.linalg.norm(hi - lo)) * 1.25

    def cam():
        c = mujoco.MjvCamera()
        c.lookat = center; c.distance = radius
        c.azimuth = 135; c.elevation = -25
        return c

    frames = []
    # wave turntable + big arm + forearm + wrist
    for t in np.linspace(0, 2*np.pi, 12, endpoint=False):
        d.ctrl[:] = 0.0
        d.ctrl[0] = 0.5 * np.sin(t)          # turntable
        d.ctrl[1] = 0.4 * np.sin(t)          # big arm pitch
        d.ctrl[2] = 0.3 * np.sin(t + 0.6)    # forearm
        d.ctrl[4] = 0.5 * np.sin(t + 1.0)    # wrist
        for _ in range(120):
            mujoco.mj_step(m, d)
        ren.update_scene(d, camera=cam())
        frames.append(ren.render())

    # contact sheet 3x4
    cols, rows = 4, 3
    h, w = frames[0].shape[:2]
    sheet = np.zeros((h*rows, w*cols, 3), np.uint8)
    for i, f in enumerate(frames):
        r, c = divmod(i, cols)
        sheet[r*h:(r+1)*h, c*w:(c+1)*w] = f
    Image.fromarray(sheet).save(os.path.join(OUT, "wave_sheet.png"))
    # save a couple of extremes
    Image.fromarray(frames[0]).save(os.path.join(OUT, "wave_a.png"))
    Image.fromarray(frames[len(frames)//2]).save(os.path.join(OUT, "wave_b.png"))
    print("qpos final", np.round(d.qpos, 3))
    print("finite", np.isfinite(d.qpos).all())

if __name__ == "__main__":
    multiprocessing.freeze_support()
    main()
