# -*- coding: utf-8 -*-
"""可动底盘 v3：保留 settle 里 4 个原始轮 body（真实 mesh、真实位姿、真实旋转），
不再用圆柱代理替换轮子。
- 车身/轮几何全部复用 CheLiang_copy_settle.xml（用户认可的静态摆正版）
- root_fix 加 freejoint，整车可平移转向
- 4 个轮 body 上各挂一个铰链（轮轴 = 轮局部 x，即 mesh 厚度方向）+ 速度伺服
- 不删轮 mesh，不改轮位姿；悬空/穿地问题先原样保留，便于对照实物再调
输出 CheLiang_copy_moving3.xml
"""
import os, numpy as np, mujoco
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_settle.xml')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_moving3.xml')

# 原始四个轮 body 名（保留 mesh/位姿，仅加铰链 + 伺服）
WHEELS = [
    ('c_75mmMaiLun_Zuo_stp_1', 'wheel_FL'),
    ('c_75mmMaiLun_Zuo_stp_2', 'wheel_RL'),
    ('c_75mmMaiLun_You_stp_1', 'wheel_FR'),
    ('c_75mmMaiLun_You_stp_2', 'wheel_RR'),
]

tree = ET.parse(SRC)
root = tree.getroot()
world = root.find('worldbody')

# 1) root_fix 加 freejoint
root_fix = None
for b in world.iter('body'):
    if b.get('name') == 'root_fix':
        root_fix = b
        break
if root_fix is not None:
    fj = ET.Element('joint'); fj.set('name', 'root_free'); fj.set('type', 'free')
    root_fix.insert(0, fj)

# 2) 给每个原始轮 body 加铰链（轮轴 = 轮局部 x，mesh 厚度方向）
body_map = {b.get('name'): b for b in world.iter('body')}
for orig, tag in WHEELS:
    bj = body_map.get(orig)
    assert bj is not None, f'missing wheel {orig}'
    # 去掉该 body 上已有 joint（若有）
    for j in list(bj.findall('joint')):
        bj.remove(j)
    jt = ET.SubElement(bj, 'joint')
    jt.set('name', tag); jt.set('type', 'hinge')
    jt.set('axis', '1 0 0')          # 轮轴沿轮局部 x（厚度方向）
    jt.set('damping', '0.05'); jt.set('armature', '0.0001')

# 3) 执行器：4 个轮速度伺服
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
    if 'MaiLun' in bn or bn.startswith('wheel'):
        print(' wheel', bn, 'xpos', np.round(dd.xpos[b], 3).tolist())
print('DST', DST)
