# -*- coding: utf-8 -*-
"""把 base_link 下的臂相关子 body 重挂到中轴转盘 JiXieBiDiZuo_1 下。
- 初始 world 位姿保持不变（相对位姿由 MuJoCo 模型 local 变换重算）
- 不动轮子，不给转盘加铰链（先静态看挂上去的效果）
输出 CheLiang_copy_torso.xml
"""
import os, numpy as np, mujoco
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_settle.xml')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_torso.xml')

# 挂到转盘下的臂相关顶层 body（其余子 body 随父子链一起走）
# 注意：大臂 DaBi 网格直接画在 base_link 本体上（没独立 body），转盘回转时不会跟着动。
# 本次只重挂独立的臂杆/电机/法兰顶层 body；大臂网格脱挂问题单独处理。
ARM_TOP = ['XiaoBi_1_1', 'S3M_D18d4H11_1', 'FaLand4D10H10D22_1',
           'FaLand8D16H10D32_1', 'FaLand8D16H10D32_4', 'FaLand4D10H10D22_2']
TORSO = 'JiXieBiDiZuo_1'

tree = ET.parse(SRC)
root = tree.getroot()
world = root.find('worldbody')

# 用 MuJoCo 读模型，重算每个 body 相对转盘的 local 位姿
m = mujoco.MjModel.from_xml_path(SRC)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

def Rof(q):
    R = np.zeros(9); mujoco.mju_quat2Mat(R, q); return R.reshape(3, 3)

def body_id(name):
    for i in range(m.nbody):
        if mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) == name:
            return i
    raise KeyError(name)

tid = body_id(TORSO)
# 注意：此模型 body_ipos/iquat 与 world 变换不一致（抽取遗留），
# 重挂相对位姿必须用 forward 后的 world 位姿 d.xpos/xquat 计算，否则零件会错位。
pt = d.xpos[tid]; Rt = Rof(d.xquat[tid]); Rti = Rt.T

body_map = {b.get('name'): b for b in world.iter('body')}
torso_el = body_map[TORSO]
base_el = body_map['base_link']

# --- 大臂 DaBi 网格原本直接画在 base_link 本体上（无独立 body），转盘转时不会跟着动。
# 新建一个 DaBi body，把 base_link 上挂 DaBi 网格的 geom 全部移过去，再挂到转盘下。
DABI = 'DaBi_link'
dabi_el = ET.Element('body'); dabi_el.set('name', DABI)
# DaBi body 与 base_link 同 world 位姿（它接管 base 上的网格，网格 geom 自带 local 偏移）
bi = body_id('base_link')
p_rel_b = Rti @ (d.xpos[bi] - pt)
Rrel_b = Rti @ Rof(d.xquat[bi])
qb = np.zeros(4); mujoco.mju_mat2Quat(qb, Rrel_b.flatten())
dabi_el.set('pos', ' '.join(f'{v:.6f}' for v in p_rel_b))
dabi_el.set('quat', ' '.join(f'{v:.6f}' for v in qb))

dabi_geoms = []
for g in list(base_el.findall('geom')):
    mn = g.get('mesh') or ''
    if 'DaBi' in mn:
        base_el.remove(g); dabi_geoms.append(g)
for g in dabi_geoms:
    dabi_el.append(g)
torso_el.append(dabi_el)

# 底盘几何一律保持认可版原样，不做移动/重挂；只处理臂杆与大臂挂接。

for nm in ARM_TOP:
    i = body_id(nm)
    pi = d.xpos[i]; Ri = Rof(d.xquat[i])
    p_rel = Rti @ (pi - pt)
    Rrel = Rti @ Ri
    qr = np.zeros(4); mujoco.mju_mat2Quat(qr, Rrel.flatten())
    el = body_map[nm]
    # 从原父节点摘出，插到转盘下
    old_parent = None
    for p in world.iter('body'):
        if el in list(p):
            old_parent = p; break
    old_parent.remove(el)
    torso_el.append(el)
    el.set('pos', ' '.join(f'{v:.6f}' for v in p_rel))
    el.set('quat', ' '.join(f'{v:.6f}' for v in qr))

tree.write(DST, encoding='utf-8', xml_declaration=True)

# 校验：新模型 world 位姿应与原模型一致（含迁走的大臂网格）
m2 = mujoco.MjModel.from_xml_path(DST)
d2 = mujoco.MjData(m2); mujoco.mj_forward(m2, d2)
maxerr = 0.0
for nm in ARM_TOP + [TORSO]:
    b1 = body_id(nm); b2 = [x for x in range(m2.nbody)
                            if mujoco.mj_id2name(m2, mujoco.mjtObj.mjOBJ_BODY, x) == nm][0]
    err = float(np.linalg.norm(d.xpos[b1] - d2.xpos[b2]))
    maxerr = max(maxerr, err)
    par2 = mujoco.mj_id2name(m2, mujoco.mjtObj.mjOBJ_BODY, m2.body_parentid[b2])
    print(f'{nm:28s} parent={par2:24s} pos_err={err:.2e}')
# 大臂网格 world 位置核对
b2 = [x for x in range(m2.nbody) if mujoco.mj_id2name(m2, mujoco.mjtObj.mjOBJ_BODY, x) == DABI][0]
print(f'{DABI:28s} parent={mujoco.mj_id2name(m2,mujoco.mjtObj.mjOBJ_BODY,m2.body_parentid[b2])} xpos={np.round(d2.xpos[b2],4).tolist()}')
print('max world pos err', maxerr)
print('DST', DST)
