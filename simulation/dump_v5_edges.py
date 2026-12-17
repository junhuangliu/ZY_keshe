import json, os, collections
import numpy as np

base = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(base, "graph.json"), encoding="utf-8"))
comps = d["components"]
edges = d["edges"]
W = {c["name"]: np.array(c["world"]).reshape(4, 4) for c in comps}
names = [c["name"] for c in comps]

groups = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))
grp = {}
for g, items in groups.items():
    for it in items:
        grp[it] = g

# adjacency
adj = collections.defaultdict(list)
for e in edges:
    adj[e["a"]].append((e["b"], e))
    adj[e["b"]].append((e["a"], e))

def center(n):
    return W[n][:3, 3]

# BFS in fixed mates: edge is rigid/fixed if types have no CONCENTRIC driving a hinge,
# but we just need distance to group anchor by geometry.
# Instead: cluster by proximity of world frames (already assembled positions).
print("=== pair distances within candidate joints (world center distance) ===")
for n in names:
    for m, e in adj[n]:
        if n >= m:
            continue
        dcm = np.linalg.norm(center(n) - center(m))
        g1, g2 = grp.get(n, "?"), grp.get(m, "?")
        flag = "  <<< CROSS-GROUP" if g1 != g2 else ""
        print(f"{dcm*1000:6.1f} mm  [{g1}] {n}  <->  [{g2}] {m}  {e['types']}{flag}")
