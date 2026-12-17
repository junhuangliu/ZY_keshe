# -*- coding: utf-8 -*-
"""把 v5 静态化：移除所有 joint（从动件锁死），套基准摆正四元数 + 落地归中，
另存为 CheLiang_v5_static.xml，离线渲染多角度预览。"""
import os, re, copy
import xml.etree.ElementTree as ET
import mujoco, numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5.xml"
DST = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_static.xml"

ROOT_QUAT = "0.65180 0.74566 0.13837 0.00000"
ROOT_POS = "-0.020982 0.025131 0.219266"

tree = ET.parse(SRC)
root = tree.getroot()

# 1) remove all <joint> elements (static, no actuators) and the whole actuator block
removed = 0
for body in root.iter("body"):
    for j in list(body.findall("joint")):
        body.remove(j)
        removed += 1
for act in list(root.findall("actuator")):
    root.remove(act)
for kf in list(root.findall("keyframe")):
    root.remove(kf)
print("removed joints:", removed)

# 2) wrap base_link in a root_fix body carrying the settle quat/pos
base = root.find(".//body[@name='base_link']")
if base is None:
    raise SystemExit("base_link not found")
parent = None
for cand in root.iter("body"):
    if base in list(cand):
        parent = cand
        break
# base_link is a direct child of world (no parent body)
root_fix = ET.Element("body", {"name": "root_fix", "pos": ROOT_POS, "quat": ROOT_QUAT})
# move base_link into root_fix
world = root.find("worldbody")
if parent is None:
    world.remove(base)
    root_fix.append(base)
    world.append(root_fix)
else:
    parent.remove(base)
    root_fix.append(base)
    parent.append(root_fix)

tree.write(DST, encoding="utf-8", xml_declaration=False)
print("written:", DST)

# load + report bbox
m = mujoco.MjModel.from_xml_path(DST)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
print("nbody", m.nbody, "njnt", m.njnt, "nmesh", m.nmesh)
pos = np.array([d.xpos[b] for b in range(m.nbody)])
print("bbox x", np.round(pos[:,0].min(),3), np.round(pos[:,0].max(),3))
print("bbox y", np.round(pos[:,1].min(),3), np.round(pos[:,1].max(),3))
print("bbox z", np.round(pos[:,2].min(),3), np.round(pos[:,2].max(),3))
