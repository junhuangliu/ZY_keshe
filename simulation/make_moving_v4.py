# -*- coding: utf-8 -*-
"""基于 v4 原始 build（32 body、30 关节、带正确父子链与位姿）做可动底盘：
- 去掉臂部/从动件多余关节（保留 4 个麦轮铰链 + root freejoint），避免固定件被当铰链产生抽搐
- 4 个麦轮加速度伺服；其余几何保留为纯静态连杆
- 保留原始 build 的摆正前几何（由 root 包一层认可版摆正四元数 + 落地归中）
输出 CheLiang_copy_moving.xml
"""
import os, re, numpy as np, mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy.xml')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_moving.xml')

WHEEL_JOINTS = {
    'ZDT_X35_L40Motor_STEP_2__c_75mmMaiLun_You_stp_2',
    'ZDT_X35_L40Motor_STEP_3__c_75mmMaiLun_You_stp_1',
    'ZDT_X35_L40Motor_STEP_1__c_75mmMaiLun_Zuo_stp_1',
    'ZDT_X35_L40Motor_STEP_4__c_75mmMaiLun_Zuo_stp_2',
}

# 四个轮子 body 名（与上面铰链子连杆对应）
WHEEL_BODIES = {
    'c_75mmMaiLun_You_stp_2',
    'c_75mmMaiLun_You_stp_1',
    'c_75mmMaiLun_Zuo_stp_1',
    'c_75mmMaiLun_Zuo_stp_2',
}
WHEEL_RADIUS = 0.0375  # 75mm 麦轮名义半径（m）
WHEEL_THICK = 0.016

s = open(SRC, encoding='utf-8').read()

# 1) 删除所有关节：只保留 4 个轮子铰链
def keep_joint(match):
    tag = match.group(0)
    name = re.search(r'name="([^"]+)"', tag)
    return tag if (name and name.group(1) in WHEEL_JOINTS) else ''

s = re.sub(r'\s*<joint\b[^>]*>', keep_joint, s)

# 2) 删除旧执行器/keyframe
s = re.sub(r'\s*<actuator>.*?</actuator>', '', s, flags=re.S)
s = re.sub(r'\s*<keyframe>.*?</keyframe>', '', s, flags=re.S)

# 3) root 包一层摆正四元数 + freejoint。先把原最外层 body 找出来。
# 原始 build 根 body 名 base_link；给它外面套 root_fix，落地归中（shift 由 bbox 算得）。
FIX_QUAT = "0.65180 0.74566 0.13837 0.00000"
SHIFT = "-0.020982 0.025131 0.219266"
s = re.sub(r'<body name="base_link"',
           f'<body name="root_fix" pos="{SHIFT}" quat="{FIX_QUAT}">\n      <freejoint name="root"/>\n      <body name="base_link"', s, count=1)
# 闭合 root_fix：在 </worldbody> 前补一个 </body>
s = s.replace('</worldbody>', '      </body>\n  </worldbody>')

# 3.5) 降低轮子铰链阻尼（原 3.18 过大，速度伺服被压到几乎不转），并给小电枢。
#     解析 XML 精确改属性，避免正则产生重复属性。
import xml.etree.ElementTree as _ET
_tmp = DST + '.tmp'
open(_tmp, 'w', encoding='utf-8').write(s)
_t = _ET.parse(_tmp)
for j in _t.iter('joint'):
    if j.get('name') in WHEEL_JOINTS:
        j.set('damping', '0.05')
        j.set('armature', '0.0001')
_t.write(_tmp, encoding='utf-8', xml_declaration=True)
s = open(_tmp, encoding='utf-8').read()
os.remove(_tmp)

# 4) 4 个轮子速度伺服
act = ['<actuator>']
for w in sorted(WHEEL_JOINTS):
    act.append(
        f'  <velocity name="{w}_wheel" joint="{w}" gear="2.0" kv="0.1" '
        f'ctrlrange="-12 12" forcerange="-15 12" />')
act.append('</actuator>')
s = s.replace('  <worldbody>', '\n'.join(act) + '\n  <worldbody>')

# 5) 每个轮子：关掉 mesh 碰撞几何，追加一个贴地圆柱代理。
#    先把正则拼好的 XML 落盘，再用解析 XML 精确处理，避免嵌套 body 被正则误截断。
open(DST, 'w', encoding='utf-8').write(s)

import xml.etree.ElementTree as ET
tree = ET.parse(DST)
root = tree.getroot()
for b in root.iter('body'):
    if b.get('name') not in WHEEL_BODIES:
        continue
    # 关闭原有 mesh 碰撞（group=3）
    for g in b.findall('geom'):
        if g.get('group') == '3':
            g.set('contype', '0'); g.set('conaffinity', '0')
    # 圆柱代理：沿局部 x（铰链轴），半径=轮半径，厚度=轮厚
    proxy = ET.SubElement(b, 'geom')
    proxy.set('name', f"{b.get('name')}_proxy")
    proxy.set('type', 'cylinder')
    proxy.set('size', f'{WHEEL_THICK/2} {WHEEL_RADIUS}')
    proxy.set('pos', '0 0 0')
    proxy.set('contype', '2'); proxy.set('conaffinity', '1')
    proxy.set('group', '3'); proxy.set('rgba', '0.3 0.3 0.3 1')
tree.write(DST, encoding='utf-8', xml_declaration=True)

mm = mujoco.MjModel.from_xml_path(DST)
dd = mujoco.MjData(mm)
mujoco.mj_forward(mm, dd)
print('njnt', mm.njnt, 'nq', mm.nq, 'nu', mm.nu, 'nbody', mm.nbody)
for a in range(mm.nu):
    an = mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_ACTUATOR, a)
    print(' act', an[:30])
# 碰撞几何最低 z（摆正前原始坐标系）
colz = []
for b in range(mm.nbody):
    for g in range(mm.body_geomadr[b], mm.body_geomadr[b] + mm.body_geomnum[b]):
        if mm.geom_group[g] != 3:
            continue
        mid = int(mm.geom_dataid[g])
        v = mm.mesh_vert[mm.mesh_vertadr[mid]:mm.mesh_vertadr[mid] + mm.mesh_vertnum[mid]]
        R = dd.xmat[b].reshape(3, 3)
        colz.append(((R @ v.T).T + dd.xpos[b])[:, 2])
colz = np.concatenate(colz)
print('raw coll z min/max', round(colz.min(), 3), round(colz.max(), 3))
print('DST', DST)
