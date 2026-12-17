# -*- coding: utf-8 -*-
"""Map v5 graph component -> exported link_name / STL prefix, and group."""
import json, os, re, collections

PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(PKG, "graph.json"), encoding="utf-8"))
groups = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))
grp = {}
for g, items in groups.items():
    for it in items:
        grp[it] = g

asset = os.path.join(PKG, "..", "CheLiang_v5_mjcf", "mjcf", "assets")
stl_prefixes = collections.Counter()
for f in os.listdir(asset):
    if f.endswith(".stl"):
        base = f[:-4]
        # strip trailing _<index>
        base = re.sub(r"_\d+$", "", base)
        stl_prefixes[base] += 1

for c in d["components"]:
    ln = c.get("link_name") or c["name"]
    print(f"{grp.get(c['name'],'?'):8s} part={c['name']}  link={ln}")
