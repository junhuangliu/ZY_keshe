# -*- coding: utf-8 -*-
"""从当前摆正贴地姿态出发，加 freejoint 让整车自由落体，落到地面后看是否稳定、不抽搐。"""
import os, re, numpy as np, mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_settle.xml')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_drop.xml')

s = open(SRC, encoding='utf-8').read()

# 去掉残留执行器/keyframe（静态版已无关节，兜底）
s = re.sub(r'\s*<position[^>]*/>', '', s)
s = re.sub(r'\s*<actuator>\s*</actuator>', '', s)
s = re.sub(r'\s*<keyframe>.*?</keyframe>', '', s, flags=re.S)

# root_fix 包一层 freejoint；保留现有摆正 pos/quat 作为初始静止位姿
m = re.search(r'<body name="root_fix" pos="([^"]+)" quat="([^"]+)"', s)
pos, quat = m.group(1), m.group(2)
s = s.replace(m.group(0),
    f'<body name="root_fix" pos="{pos}" quat="{quat}">\n      <freejoint name="root"/>')

open(DST, 'w', encoding='utf-8').write(s)

mm = mujoco.MjModel.from_xml_path(DST)
dd = mujoco.MjData(mm)
mujoco.mj_forward(mm, dd)
print('njnt', mm.njnt, 'nq', mm.nq, 'nbody', mm.nbody)
print('init root xyz', np.round(dd.qpos[:3], 3))

# 先抬高一点悬空再落，避免初始就贴地产生穿透；这里保持当前高度，跑物理看收敛
for i in range(4000):
    mujoco.mj_step(mm, dd)
    if not np.isfinite(dd.qpos).all():
        print('NaN/Inf at step', i)
        break
print('after 4000 steps: root z', round(float(dd.qpos[2]), 3),
      'finite', bool(np.isfinite(dd.qpos).all()),
      'finite qvel', bool(np.isfinite(dd.qvel).all()))

# 碰撞几何落地后 z
colz = []
for b in range(mm.nbody):
    for g in range(mm.body_geomadr[b], mm.body_geomadr[b] + mm.body_geomnum[b]):
        if mm.geom_group[g] != 3:
            continue
        mid = int(mm.geom_dataid[g])
        v = mm.mesh_vert[mm.mesh_vertadr[mid]:mm.mesh_vertadr[mid] + mm.mesh_vertnum[mid]]
        R = dd.xmat[b].reshape(3, 3)
        vw = (R @ v.T).T + dd.xpos[b]
        colz.append(vw[:, 2])
colz = np.concatenate(colz)
print('rest collision z min/max', round(colz.min(), 3), round(colz.max(), 3))
print('DST', DST)
