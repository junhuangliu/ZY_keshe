# -*- coding: utf-8 -*-
"""中轴转盘查看器：静态展示臂杆已挂到转盘 JiXieBiDiZuo_1 下（初始位姿不变）。
- 模型: CheLiang_copy_torso.xml（无 freejoint、无关节，纯静态，不抽搐）
- 打开后用鼠标拖拽旋转/缩放查看；此版先只看挂接效果，不给转盘加回转关节。
"""
import os, mujoco, numpy as np, time
import mujoco.viewer as viewer

HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_torso.xml')
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

print('nbody', m.nbody, 'njnt', m.njnt, flush=True)

v = viewer.launch_passive(m, d)
v.cam.lookat[:] = [0, 0, 0.18]
v.cam.distance = 0.8
v.cam.azimuth = 135
v.cam.elevation = 20
v.sync()
print('viewer running:', v.is_running(), flush=True)

while v.is_running():
    mujoco.mj_step(m, d)
    v.sync()
    time.sleep(0.005)

print('viewer closed', flush=True)
