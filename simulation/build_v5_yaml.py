# -*- coding: utf-8 -*-
"""Resolve the three hinges whose anchor pair has no direct concentric mate:
pull the real shaft axis from the concentric mate that links the anchor's host
motor/gearbox to the next segment (same joint shaft), and rewrite the yaml rows
with explicit axis_dir/axis_point.
"""
import json, os, re, collections
import numpy as np

PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
groups = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))
grp = {it: g for g, items in groups.items() for it in items}
d = json.load(open(os.path.join(PKG, "graph.json"), encoding="utf-8"))
comps = {c["name"]: c for c in d["components"]}
adj = collections.defaultdict(list)
for e in d["edges"]:
    adj[e["a"]].append(e); adj[e["b"]].append(e)

# Desired chain and the mate pair that carries the real shaft axis for each hinge.
# (parent, child, axis_mate_a, axis_mate_b)
chain = [
    ("底盘1-1", "机械臂底座-1", "底盘1-1", "机械臂底座-1"),
    ("机械臂底座-1", "大臂2_1-1", "机械臂底座固定_1-1", "大臂2_2-2"),   # 大臂俯仰轴
    ("大臂2_1-1", "小臂_1-1", "大臂2_1-1", "小臂_1-1"),
    ("小臂_1-1", "四轴臂-2", "ZDT_X35_L40Motor.STEP-9", "四轴臂-2"),      # 四轴(桡)轴
    ("四轴臂-2", "五轴固定-1", "四轴臂-2", "五轴固定-1"),
    ("五轴固定-1", "ZDT_X28_L32Motor.STEP-1", "五轴固定-1", "ZDT_X28_L32Motor.STEP-1"),  # 末端WIDTH/COINCIDENT
]

def mate_axis(a, b):
    for e in adj[a]:
        o = e["b"] if e["a"] == a else e["a"]
        if o == b and e.get("axis_dir"):
            return e["axis_dir"], e.get("axis_point")
    return None, None

# fallbacks captured from graph inspection
fallback = {
    ("底盘1-1", "机械臂底座-1"): (
        [0.1799788026497757, -0.9723352216168212, 0.1489021403476813],
        [-1.2302861704533228, 0.31020621980731716, -0.4834102342102225]),
    ("五轴固定-1", "ZDT_X28_L32Motor.STEP-1"): (
        [-0.7825587239685086, 0.4474449228953529, 0.4328913079699701],
        [-1.226, 0.463, -0.401]),
}

BASE = "底盘1-1"
anchor = {
    "底盘": BASE,
    "中轴转盘": "机械臂底座-1",
    "大臂": "大臂2_1-1",
    "小臂": "小臂_1-1",
    "腕关节": "五轴固定-1",
    "桡关节": "四轴臂-2",
    "顶部法兰轴": "ZDT_X28_L32Motor.STEP-1",
}

rows = []
seen = {BASE}
active = []
for p, c, ma, mb in chain:
    ax, pt = mate_axis(ma, mb)
    if ax is None and (p, c) in fallback:
        ax, pt = fallback[(p, c)]
    active.append({"parent": p, "child": c, "type": "revolute",
                   "axis_dir": ax, "axis_point": pt,
                   "lower": -3.14159, "upper": 3.14159})
    seen.add(c)

def fixed_parent(n):
    g = grp.get(n)
    for e in adj[n]:
        o = e["b"] if e["a"] == n else e["a"]
        if grp.get(o) == g and o in seen:
            return o
    return anchor.get(g, BASE)

for cname in comps:
    if cname in seen:
        continue
    rows.append({"parent": fixed_parent(cname), "child": cname, "type": "fixed"})
    seen.add(cname)

def fmt(v):
    if isinstance(v, list):
        return "[" + ", ".join(f"{x:.9g}" for x in v) + "]"
    return str(v)

lines = ["# v5 kinematic tree -- base chassis fixed, turntable revolute, arm chain below.",
         "base: 底盘1-1", "no_expand:"]
stems = set()
for c in comps.values():
    if c["is_subassembly"]:
        stems.add(os.path.splitext(os.path.basename(c["part_path"]))[0])
for s in sorted(stems):
    lines.append(f"  - {s}")
lines.append("joints:")
for r in active:
    lines.append(f"  - parent: {r['parent']}")
    lines.append(f"    child:  {r['child']}")
    lines.append(f"    type:   revolute")
    if r.get("axis_dir"):
        lines.append(f"    axis_dir: {fmt(r['axis_dir'])}")
    if r.get("axis_point"):
        lines.append(f"    axis_point: {fmt(r['axis_point'])}")
    lines.append(f"    lower: {r['lower']}")
    lines.append(f"    upper: {r['upper']}")
for r in rows:
    lines.append(f"  - parent: {r['parent']}")
    lines.append(f"    child:  {r['child']}")
    lines.append(f"    type:   fixed")

out = os.path.join(PKG, "CheLiang_v5.joints.yaml")
open(out, "w", encoding="utf-8").write("\n".join(lines) + "\n")
print("wrote", out, "rows:", len(active) + len(rows))
for r in active:
    print("revolute", r["parent"], "->", r["child"], "axis=", r["axis_dir"])
