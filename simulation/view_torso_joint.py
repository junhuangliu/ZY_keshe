# -*- coding: utf-8 -*-
"""转盘回转操控查看器。
- 模型: CheLiang_copy_torso_joint.xml（底盘固定，转盘 1 个 hinge + 速度伺服）
- 键盘: ← 转盘左转 / → 右转 / ↑ 停住；也可 A/D。松开后保持当前角速度。
- 鼠标: 拖拽旋转视角、滚轮缩放。
"""
import os, mujoco, numpy as np, time
import mujoco.viewer as viewer

HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_torso_joint.xml')
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

act = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'torso_yaw_act')
joint = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'torso_yaw')
dof = m.jnt_dofadr[joint]

yaw_rate = 0.0
STEP = 0.6
MAXV = 3.0

def on_key(key):
    global yaw_rate
    if key in (263, 97, 65):      # left / A
        yaw_rate -= STEP
    elif key in (262, 100, 68):   # right / D
        yaw_rate += STEP
    elif key == 265:              # up: stop
        yaw_rate = 0.0
    yaw_rate = float(np.clip(yaw_rate, -MAXV, MAXV))

v = viewer.launch_passive(m, d, key_callback=on_key)
v.cam.lookat[:] = [0, 0, 0.18]
v.cam.distance = 0.8
v.cam.azimuth = 135
v.cam.elevation = 20
v.sync()
print('viewer running:', v.is_running(), '| <-/A 左转  ->/D 右转  ↑ 停', flush=True)

while v.is_running():
    d.ctrl[act] = yaw_rate
    mujoco.mj_step(m, d)
    v.sync()
    time.sleep(0.005)

print('viewer closed', flush=True)
