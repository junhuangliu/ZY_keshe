# -*- coding: utf-8 -*-
"""Read v5 graph + groups, print clean kinematic intent: chassis fixed, turntable
as the only chassis->arm revolute, arm chain under the turntable.
Also dump per-component world frame and candidate active joints (concentric mates).
"""
import json, os, collections, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(PKG, "graph.json"), encoding="utf-8"))
comps = d["components"]
edges = d["edges"]
groups = json.load(open(os.path.join(HERE, "tree_groups.json"), encoding="utf-8"))
grp = {}
for g, items in groups.items():
    for it in items:
        grp[it] = g

by_name = {c["name"]: c for c in comps}
adj = collections.defaultdict(list)
for e in edges:
    adj[e["a"]].append(e)
    adj[e["b"]].append(e)

# Candidate active joints: a concentric mate between two DIFFERENT group members
# that are not fasteners / pulleys / bearings / flanges / shims / reducers.
PASSIVE_MARK = ("bearing", "gb-", "法兰", "FaLand", "S3M", "皮带", "垫片", "JianSuQi",
                "减速器", "轮轴法兰", "LunZhou")
def is_passive(n):
    ln = n.lower()
    return any(k.lower() in ln for k in PASSIVE_MARK)

print("=== Components by group ===")
for g, items in groups.items():
    print(f"\n[{g}]")
    for it in items:
        c = by_name.get(it)
        if c is None:
            print("  MISSING:", it); continue
        t = np.array(c["world"]).reshape(4, 4)[:3, 3]
        print(f"  {it}  center=({t[0]:+.3f},{t[1]:+.3f},{t[2]:+.3f})")

print("\n=== Cross-group mates (potential active joints) ===")
for e in edges:
    a, b = e["a"], e["b"]
    ga, gb = grp.get(a, "?"), grp.get(b, "?")
    if ga != gb:
        ax = e.get("axis_dir")
        pt = e.get("axis_point")
        print(f"  [{ga}] {a}  <->  [{gb}] {b}  types={e['types']}")
        if ax:
            print(f"      axis_dir={ax}  point={pt}")
