# -*- coding: utf-8 -*-
import json, os, collections
import xml.etree.ElementTree as ET

XML = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5.xml"
GROUPS = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))

def grp(name):
    for g, items in GROUPS.items():
        if name in items:
            return g
    return "?"

tree = ET.parse(XML)
root = tree.getroot()
world = root.find("worldbody")

def body_children(b):
    return b.findall("body")

rows = []
def walk(b, par, depth):
    nm = b.get("name")
    geoms = [g.get("mesh") for g in b.findall("geom")]
    joints = [j.get("name") for j in b.findall("joint")]
    rows.append((depth, par, nm, grp(nm), len(geoms), joints))
    for c in body_children(b):
        walk(c, nm, depth+1)

for b in world.findall("body"):
    walk(b, "world", 0)

for depth, par, nm, g, ng, joints in rows:
    print(f"{'  '*depth}[{g}] {nm}  meshes={ng}  par={par}")
    for j in joints:
        print(f"{'  '*depth}    joint: {j}")
