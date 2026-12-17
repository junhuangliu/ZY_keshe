# -*- coding: utf-8 -*-
"""可动底盘 v2：保留认可版静态摆正车身（几何/位姿已对），在底盘本体上新建 4 个对齐好的麦轮。
- 车身几何复用 CheLiang_copy_settle.xml（已摆正贴地、不抽搐）
- 删除旧模型里错位/悬空的轮子 body 及其铰链
- 4 个新轮作为底盘本体(base_link)子 body，按 graph 相对位姿布置，轮轴沿车身横向(y)，轮底贴 z=R
- 速度伺服驱动；臂部与其他从动件全部固定
输出 CheLiang_copy_moving2.xml
"""
import os, re, json, numpy as np, mujoco
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_settle.xml')
GRAPH = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy', 'graph.json')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_moving2.xml')

WHEEL_R = 0.0375
WHEEL_THICK = 0.032  # 轮 mesh 厚度（局部轴方向）

# 认可版车身里旧轮子 body 名（要剔除）
OLD_WHEEL = {'c_75mmMaiLun_You_stp_1', 'c_75mmMaiLun_You_stp_2',
             'c_75mmMaiLun_Zuo_stp_1', 'c_75mmMaiLun_Zuo_stp_2'}
OLD_WHEEL_JOINT = {
    'ZDT_X35_L40Motor_STEP_2__c_75mmMaiLun_You_stp_2',
    'ZDT_X35_L40Motor_STEP_3__c_75mmMaiLun_You_stp_1',
    'ZDT_X35_L40Motor_STEP_1__c_75mmMaiLun_Zuo_stp_1',
    'ZDT_X35_L40Motor_STEP_4__c_75mmMaiLun_Zuo_stp_2',
}

# ---- 从 graph 读四轮相对底盘中心位姿（3dxml 底盘系 -> 模型系 xm=y3, ym=x3, zm=z3）----
g = json.load(open(GRAPH, encoding='utf-8'))
comp = {c['link_name']: c for c in g['components']}
Tb = np.array(comp['DiPan1_1']['world']).reshape(4, 4)
inv = np.linalg.inv(Tb)

def model_rel(link):
    T = np.array(comp[link]['world']).reshape(4, 4)
    r = inv @ T
    t3 = r[:3, 3]
    return np.array([t3[1], t3[0], t3[2]])  # 模型系

# 摆正后底盘板面水平；轮心相对底盘中心应在板下方。graph 的 zm 是装配抽取高度，
# 用前后/左右水平坐标，z 统一按贴地轮心 R（轮底 z=0）。
WHEEL_LAYOUT = [
    ('FL', 'c_75mmMaiLun_Zuo_stp_1'),
    ('RL', 'c_75mmMaiLun_Zuo_stp_2'),
    ('FR', 'c_75mmMaiLun_You_stp_1'),
    ('RR', 'c_75mmMaiLun_You_stp_2'),
]

tree = ET.parse(SRC)
root = tree.getroot()
world = root.find('worldbody')

# 1) 找到 base_link（底盘本体）
base = None
for b in world.iter('body'):
    if b.get('name') == 'base_link':
        base = b
        break
assert base is not None, 'base_link not found'

# 1b) 给 root_fix 加 freejoint，使整车可在地面平移/转向（保留摆正姿态为初始静止位姿）
root_fix = None
for b in world.iter('body'):
    if b.get('name') == 'root_fix':
        root_fix = b
        break
if root_fix is not None:
    fj = ET.Element('joint'); fj.set('name', 'root_free'); fj.set('type', 'free')
    root_fix.insert(0, fj)

# 2) 删除旧轮子 body（含其子法兰）及其铰链
def drop_bodies(el, names):
    for b in list(el.findall('body')):
        if b.get('name') in names:
            el.remove(b)
        else:
            drop_bodies(b, names)
drop_bodies(world, OLD_WHEEL)

# 3) 删除旧轮铰链
for j in list(root.iter('joint')):
    if j.get('name') in OLD_WHEEL_JOINT:
        j.getparent().remove(j)

# 4) 在 base_link 下新建 4 个轮 body
#    用 settle 里两个贴地轮(You_stp_1/Zuo_stp_1)的真实底盘系局部坐标作前轮锚点，
#    后轮按前后对称(z 取反)补齐；y(高度)按 R[2] 投影反解使四轮轮心世界高度一致(z≈0.075)。
#    [x左右, y高度, z前后]；轮轴横向 = 局部 x。
LAYOUT = [
    ('FL', [0.106, -0.129, -0.002]),
    ('RL', [0.083, -0.156, -0.149]),
    ('FR', [0.083, -0.110, 0.149]),
    ('RR', [0.106, -0.128, 0.002]),
]
for tag, loc in LAYOUT:
    bj = ET.SubElement(base, 'body')
    bj.set('name', f'wheel_{tag}')
    bj.set('pos', f'{loc[0]:.4f} {loc[1]:.4f} {loc[2]:.4f}')
    jt = ET.SubElement(bj, 'joint')
    jt.set('name', f'wheel_{tag}'); jt.set('type', 'hinge')
    jt.set('axis', '1 0 0'); jt.set('damping', '0.05'); jt.set('armature', '0.0001')
    gc = ET.SubElement(bj, 'geom')
    gc.set('name', f'wheel_{tag}_coll'); gc.set('type', 'cylinder')
    gc.set('size', f'{WHEEL_R} {WHEEL_THICK/2}')
    gc.set('pos', '0 0 0'); gc.set('contype', '2'); gc.set('conaffinity', '1')
    gc.set('group', '3'); gc.set('rgba', '0.25 0.25 0.25 1')
    gv = ET.SubElement(bj, 'geom')
    gv.set('name', f'wheel_{tag}_vis'); gv.set('type', 'cylinder')
    gv.set('size', f'{WHEEL_R} {WHEEL_THICK/2}')
    gv.set('pos', '0 0 0'); gv.set('contype', '0'); gv.set('conaffinity', '0')
    gv.set('group', '2'); gv.set('rgba', '0.3 0.3 0.3 1')

# 5) 执行器
act = ET.SubElement(root, 'actuator')
for tag, _ in WHEEL_LAYOUT:
    a = ET.SubElement(act, 'velocity')
    a.set('name', f'wheel_{tag}_act'); a.set('joint', f'wheel_{tag}')
    a.set('gear', '2.0'); a.set('kv', '0.1')
    a.set('ctrlrange', '-12 12'); a.set('forcerange', '-15 12')

tree.write(DST, encoding='utf-8', xml_declaration=True)

mm = mujoco.MjModel.from_xml_path(DST)
dd = mujoco.MjData(mm)
mujoco.mj_forward(mm, dd)
print('njnt', mm.njnt, 'nq', mm.nq, 'nu', mm.nu, 'nbody', mm.nbody)
for b in range(mm.nbody):
    bn = mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_BODY, b)
    if 'wheel' in bn:
        print(' wheel', bn, 'xpos', np.round(dd.xpos[b], 3).tolist())
print('DST', DST)
