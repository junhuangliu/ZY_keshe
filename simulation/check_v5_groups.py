# -*- coding: utf-8 -*-
import json, os, collections
p = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5\graph.json"
d = json.load(open(p, encoding="utf-8"))
comps = {c["name"]: c for c in d["components"]}
edges = d["edges"]
parent = {e["b"]: e["a"] for e in edges}
children = collections.defaultdict(list)
for b, a in parent.items():
    children[a].append(b)

groups = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))
# group files are lists of sw component names
def find_group(name):
    for g, items in groups.items():
        if name in items:
            return g
    return "?"

# roots: comps with no parent
roots = [n for n in comps if n not in parent]
print("roots:", roots)
print("\n-- tree --")
def walk(n, depth=0):
    g = find_group(n)
    print("  "*depth + f"[{g}] {n} fixed={comps[n].get('fixed')}")
    for c in children.get(n, []):
        walk(c, depth+1)
for r in roots:
    walk(r)
