# -*- coding: utf-8 -*-
"""Interactive MuJoCo viewer for the v5 arm-mobile chassis.
The built-in MuJoCo GUI exposes the six position-servo sliders in its left control
panel (Actuators group). Drag them to drive each arm joint; R resets to home.
This script just opens the approved settle model and keeps the physics running.
"""
import os, multiprocessing
import numpy as np
import mujoco
import mujoco.viewer

XML = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_settle.xml"

def main():
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)

    def key_callback(key):
        if key in (ord("r"), ord("R")):
            d.ctrl[:] = 0.0
        return None

    with mujoco.viewer.launch_passive(m, d, key_callback=key_callback) as viewer:
        viewer.cam.distance = 0.9
        viewer.cam.elevation = -25
        while viewer.is_running():
            mujoco.mj_step(m, d)
            viewer.sync()

if __name__ == "__main__":
    multiprocessing.freeze_support()
    main()
