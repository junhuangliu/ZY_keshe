import json, os
import numpy as np

base = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(base, "graph.json"), encoding="utf-8"))
comps = d["components"]
groups = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))
grp = {}
for g, items in groups.items():
    for it in items:
        grp[it] = g

def frame(n):
    c = [c for c in comps if c["name"] == n][0]
    return np.array(c["world"]).reshape(4, 4)

anchor = "底盘1-1"
Wa = frame(anchor); Ra = Wa[:3, :3]; Ta = Wa[:3, 3]; Rai = Ra.T

from scipy.spatial.transform import Rotation
for c in comps:
    n = c["name"]
    W = frame(n)
    rel_t = Rai @ (W[:3, 3] - Ta)
    q = Rotation.from_matrix(Rai @ W[:3, :3]).as_quat()
    print(f"{n} | rel_t={rel_t[0]:+.4f},{rel_t[1]:+.4f},{rel_t[2]:+.4f} | q={q[3]:+.4f},{q[0]:+.4f},{q[1]:+.4f},{q[2]:+.4f} | mesh={c.get('mesh_file')}")
