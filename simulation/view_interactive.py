# -*- coding: utf-8 -*-
import os, mujoco, numpy as np, time
import mujoco.viewer as viewer
HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "CheLiang_level.xml")
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
body = d.xpos[1:]; center = body.mean(0); extent = (body.max(0)-body.min(0)).max()

v = viewer.launch_passive(m, d)
# 相机目标点锁在模型中心，距离/方位角对准模型正面
v.cam.lookat[:] = center
v.cam.distance = extent * 2.5
v.cam.azimuth = 180      # 正面（与 v_back 一致：底盘板+臂可见）
v.cam.elevation = -15
v.sync()
print("center", np.round(center,3), "extent", round(extent,3), flush=True)
print("viewer running:", v.is_running(), flush=True)
while v.is_running():
    v.sync(); time.sleep(0.01)
print("viewer closed", flush=True)
