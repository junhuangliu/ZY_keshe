# -*- coding: utf-8 -*-
"""在 torso 静态模型上给中轴转盘加回转铰链 + 速度伺服。
- 转盘 JiXieBiDiZuo_1：hinge，轴沿中轴（固定座/转盘 local [-0.8348,-0.3363,0.4359]，等价 world [-0.18,0.972,-0.149]）
- 底盘不加 freejoint（固定在摆正位置，不落地、不飘）；只让转盘带着臂转
- 速度伺服：查看器按键控制转盘回转
输出 CheLiang_copy_torso_joint.xml
"""
import os, numpy as np, mujoco
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_torso.xml')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_torso_joint.xml')

TORSO = 'JiXieBiDiZuo_1'
JOINT = 'torso_yaw'
# 中轴 local 方向：local y 的 world 投影竖直分量 0.903，最接近直立回转轴（local x≈0.038、local z≈0.427、graph 轴≈-0.149 均偏斜）。
AXIS = '0 1 0'

tree = ET.parse(SRC)
root = tree.getroot()
world = root.find('worldbody')

body_map = {b.get('name'): b for b in world.iter('body')}
torso_el = body_map[TORSO]

# 清掉旧 joint（若有），加 hinge
for j in list(torso_el.findall('joint')):
    torso_el.remove(j)
jt = ET.SubElement(torso_el, 'joint')
jt.set('name', JOINT)
jt.set('type', 'hinge')
jt.set('axis', AXIS)
jt.set('damping', '0.05')
jt.set('armature', '0.0005')
jt.set('range', '-3.14159 3.14159')

act = ET.SubElement(root, 'actuator')
a = ET.SubElement(act, 'velocity')
a.set('name', 'torso_yaw_act')
a.set('joint', JOINT)
a.set('gear', '3.0'); a.set('kv', '0.2')
a.set('ctrlrange', '-3 3'); a.set('forcerange', '-20 20')

# 根 body 焊在 world：根 body 不挂任何 joint（默认即固定在世界原点位姿），
# 杜绝底盘被反作用/重力带动漂移；只有转盘铰链可动。无需额外 joint 元素。
root_fix = next((b for b in world.iter('body') if b.get('name') == 'root_fix'), None)

tree.write(DST, encoding='utf-8', xml_declaration=True)

m = mujoco.MjModel.from_xml_path(DST)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
print('njnt', m.njnt, 'nu', m.nu, 'nbody', m.nbody)
jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, JOINT)
print('joint axis world', np.round(m.jnt_axis[jid], 4).tolist())
print('DST', DST)
