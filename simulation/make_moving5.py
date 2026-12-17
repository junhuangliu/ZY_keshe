# -*- coding: utf-8 -*-
"""可动底盘 v5：完全保留 settle 原始父子链、原始轮位姿/旋转/网格（不重挂、不改挂点）。
- 只做最小改动：root_fix 加 freejoint；四个原始轮 body 各加一个绕自身轮轴的铰链 + 速度伺服
- 轮轴 = 轮局部 x（mesh 厚度方向，截面圆在 yz 平面圆心恒定，已验证）
- 不删轮、不移轮、不调高度；跑偏/悬空沿用装配原样，先把“轮子在轴上转”这一件事做对
输出 CheLiang_copy_moving5.xml
"""
import os, numpy as np, mujoco
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_settle.xml')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_moving5.xml')

WHEELS = [
    ('c_75mmMaiLun_Zuo_stp_1', 'wheel_FL'),
    ('c_75mmMaiLun_Zuo_stp_2', 'wheel_RL'),
    ('c_75mmMaiLun_You_stp_1', 'wheel_FR'),
    ('c_75mmMaiLun_You_stp_2', 'wheel_RR'),
]

tree = ET.parse(SRC)
root = tree.getroot()
world = root.find('worldbody')

# root freejoint
root_fix = next((b for b in world.iter('body') if b.get('name') == 'root_fix'), None)
if root_fix is not None:
    fj = ET.Element('joint'); fj.set('name', 'root_free'); fj.set('type', 'free')
    root_fix.insert(0, fj)

body_map = {b.get('name'): b for b in world.iter('body')}
for orig, tag in WHEELS:
    bj = body_map[orig]
    for j in list(bj.findall('joint')):
        bj.remove(j)
    jt = ET.SubElement(bj, 'joint')
    jt.set('name', tag); jt.set('type', 'hinge')
    jt.set('axis', '1 0 0')   # 轮轴沿轮局部 x（厚度方向）
    jt.set('damping', '0.05'); jt.set('armature', '0.0001')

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
        print(' wheel', bn, 'xpos', np.round(dd.xpos[b], 3).tolist(),
              'parent', mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_BODY, mm.body_parentid[b]))
print('DST', DST)
