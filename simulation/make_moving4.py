# -*- coding: utf-8 -*-
"""可动底盘 v4：保留原始轮网格，但把四个轮统一挂到底盘本体(base_link)下，
保持各自在 settle 里的世界位姿（pos/quat 换算到 base 局部系），消除原装配里
两轮被挂到臂件导致悬空、整车一开跑就歪的问题。
- 车身/轮几何全部复用 CheLiang_copy_settle.xml
- root_fix 加 freejoint；四轮加铰链(轮轴=轮局部 x) + 速度伺服
- 不换轮网格、不改轮盘外形；只调整父子挂载与挂点高度到四轮同时着地
输出 CheLiang_copy_moving4.xml
"""
import os, numpy as np, mujoco
import xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_settle.xml')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_moving4.xml')

# 原始轮 body 名 -> 新关节/执行器名；顺序: 左前,左后,右前,右后
WHEELS = [
    ('c_75mmMaiLun_Zuo_stp_1', 'wheel_FL'),
    ('c_75mmMaiLun_Zuo_stp_2', 'wheel_RL'),
    ('c_75mmMaiLun_You_stp_1', 'wheel_FR'),
    ('c_75mmMaiLun_You_stp_2', 'wheel_RR'),
]

# 先用 MuJoCo 读 settle，算出每个轮在 base_link 局部系的位姿
m0 = mujoco.MjModel.from_xml_path(SRC)
d0 = mujoco.MjData(m0)
mujoco.mj_forward(m0, d0)
bv = [b for b in range(m0.nbody)
      if mujoco.mj_id2name(m0, mujoco.mjtObj.mjOBJ_BODY, b) == 'base_link'][0]
base_xpos = d0.xpos[bv]
Rb = d0.xmat[bv].reshape(3, 3)

wheel_local = {}
for orig, tag in WHEELS:
    b = [b for b in range(m0.nbody)
         if mujoco.mj_id2name(m0, mujoco.mjtObj.mjOBJ_BODY, b) == orig][0]
    loc = Rb.T @ (d0.xpos[b] - base_xpos)
    Rw = d0.xmat[b].reshape(3, 3)
    Rloc = Rb.T @ Rw
    qloc = Rotation.from_matrix(Rloc).as_quat()[[3, 0, 1, 2]]
    wheel_local[orig] = (loc, qloc)
    print(orig, 'local pos', np.round(loc, 4).tolist(),
          'quat', np.round(qloc, 4).tolist())

# ---- 解析 XML ----
tree = ET.parse(SRC)
root = tree.getroot()
world = root.find('worldbody')
body_map = {b.get('name'): b for b in world.iter('body')}
base = body_map['base_link']

# root_fix freejoint
root_fix = next((b for b in world.iter('body') if b.get('name') == 'root_fix'), None)
if root_fix is not None:
    fj = ET.Element('joint'); fj.set('name', 'root_free'); fj.set('type', 'free')
    root_fix.insert(0, fj)

# 悬空两轮降到与贴地轮轮心同高（center z≈0.075），y 按 R[2] 投影反解
LEVEL_Y = {
    'c_75mmMaiLun_Zuo_stp_2': -0.181,
    'c_75mmMaiLun_You_stp_2': -0.163,
}
for orig, tag in WHEELS:
    bj = body_map[orig]
    # 直接从原父节点 remove
    for p in world.iter('body'):
        if bj in list(p):
            p.remove(bj)
            break
    loc, qloc = wheel_local[orig]
    if orig in LEVEL_Y:
        loc[1] = LEVEL_Y[orig]
    bj.set('pos', f'{loc[0]:.5f} {loc[1]:.5f} {loc[2]:.5f}')
    bj.set('quat', f'{qloc[0]:.5f} {qloc[1]:.5f} {qloc[2]:.5f} {qloc[3]:.5f}')
    # 清掉旧 joint
    for j in list(bj.findall('joint')):
        bj.remove(j)
    # 挂到 base 下
    base.append(bj)
    jt = ET.SubElement(bj, 'joint')
    jt.set('name', tag); jt.set('type', 'hinge')
    jt.set('axis', '1 0 0')
    jt.set('damping', '0.05'); jt.set('armature', '0.0001')

# 执行器
act = ET.SubElement(root, 'actuator')
for orig, tag in WHEELS:
    a = ET.SubElement(act, 'velocity')
    a.set('name', f'{tag}_act'); a.set('joint', tag)
    a.set('gear', '2.0'); a.set('kv', '0.1')
    a.set('ctrlrange', '-12 12'); a.set('forcerange', '-15 12')

tree.write(DST, encoding='utf-8', xml_declaration=True)

mm = mujoco.MjModel.from_xml_path(DST)
dd = mujoco.MjData(mm)
mujoco.mj_forward(mm, dd)
print('njnt', mm.njnt, 'nq', mm.nq, 'nu', mm.nu, 'nbody', mm.nbody)
for b in range(mm.nbody):
    bn = mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_BODY, b)
    if 'MaiLun' in bn:
        print(' wheel', bn, 'xpos', np.round(dd.xpos[b], 3).tolist())
print('DST', DST)
