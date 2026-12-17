# -*- coding: utf-8 -*-
import os, mujoco, numpy as np, time
import mujoco.viewer as viewer
HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, "sw_graph", "CheLiang_v4", "CheLiang_copy_mjcf", "mjcf", "CheLiang_copy_drop.xml")
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
body = d.xpos[1:]; center = body.mean(0); extent = (body.max(0)-body.min(0)).max()

v = viewer.launch_passive(m, d)
# 相机目标点锁在模型中心，距离/方位角对准模型正面
v.cam.lookat[:] = [0, 0, 0.15]
v.cam.distance = 1.5
v.cam.azimuth = 135
v.cam.elevation = -20
v.sync()
print("center", np.round(center,3), "extent", round(extent,3), flush=True)
print("viewer running:", v.is_running(), flush=True)
# 自由落体：每步推进物理，整车从当前姿态落下并停稳
while v.is_running():
    mujoco.mj_step(m, d)
    v.sync(); time.sleep(0.005)
print("viewer closed", flush=True)
