# -*- coding: utf-8 -*-
"""可动底盘查看器：4 个麦轮速度伺服 + root freejoint。
- 初始四轮同速缓慢前进；键盘方向键可临时调速：↑加速前进、↓后退、←→差速转向（按相对速度）。
- 模型: CheLiang_copy_moving.xml
"""
import os, mujoco, numpy as np, time
import mujoco.viewer as viewer

HERE = os.path.dirname(os.path.abspath(__file__))
xml = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_moving5.xml')
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

# 4 个轮子执行器顺序（与 XML actuator 顺序一致）
act_names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a) for a in range(m.nu)]
print('actuators:', [n[:24] for n in act_names], flush=True)

# 目标轮速（rad/s），左右两组差速。默认直行较快。
v_left, v_right = 8.0, 8.0
STEP = 1.0
MAXV = 12.0

def on_key(key):
    global v_left, v_right
    if key == 265:  # up
        v_left += STEP; v_right += STEP
    elif key == 266:  # down
        v_left -= STEP; v_right -= STEP
    elif key == 263:  # left
        v_left -= STEP; v_right += STEP
    elif key == 262:  # right
        v_left += STEP; v_right -= STEP

v = viewer.launch_passive(m, d, key_callback=on_key)
v.cam.lookat[:] = [0, 0, 0.15]
v.cam.distance = 1.5
v.cam.azimuth = 135
v.cam.elevation = -20
v.sync()
print("viewer running:", v.is_running(), flush=True)

while v.is_running():
    left = np.clip(v_left, -MAXV, MAXV)
    right = np.clip(v_right, -MAXV, MAXV)
    # 执行器：wheel_FL/RL=左, wheel_FR/RR=右
    for a in range(m.nu):
        an = act_names[a]
        if '_FL' in an or '_RL' in an:
            d.ctrl[a] = left
        else:
            d.ctrl[a] = right
    mujoco.mj_step(m, d)
    v.sync()
    time.sleep(0.005)

print("viewer closed", flush=True)
