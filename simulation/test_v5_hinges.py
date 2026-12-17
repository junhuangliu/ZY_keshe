# -*- coding: utf-8 -*-
"""Test the three unresolved hinges: drive each to a target angle and confirm
the arm segment actually rotates about the mate axis (not the default world Z).
"""
import os, multiprocessing
import numpy as np
import mujoco

XML = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_settle.xml"

def main():
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    # joint order
    jnames = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt)]
    print("joints:", jnames)
    # move each joint alone by +0.6 rad, record child body marker displacement
    target = 0.6
    for ji, jn in enumerate(jnames):
        mujoco.mj_resetData(m, d)
        d.ctrl[:] = 0.0
        # set servo target for this joint
        d.ctrl[ji] = target
        for _ in range(2000):
            mujoco.mj_step(m, d)
        # child body = joint's body
        body = m.jnt_bodyid[ji]
        bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body)
        print(f"joint {jn:38s} child={bname:18s} q={d.qpos[ji]:+.3f} "
              "xpos=", np.round(d.xpos[body], 3))

if __name__ == "__main__":
    multiprocessing.freeze_support()
    main()
