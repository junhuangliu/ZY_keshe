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

# Chassis anchor = 底盘1-1
anchor = "底盘1-1"
Wa = frame(anchor)
Ra = Wa[:3, :3]
Ta = Wa[:3, 3]
Rai = Ra.T
print("anchor", anchor, "center", Ta)

for c in comps:
    n = c["name"]
    W = frame(n)
    R = W[:3, :3]; t = W[:3, 3]
    rel_t = Rai @ (t - Ta)
    rel_R = Rai @ R
    print(f"\n[{grp.get(n,'?')}] {n}")
    print(f"  rel_t = [{rel_t[0]:+.4f}, {rel_t[1]:+.4f}, {rel_t[2]:+.4f}]")
    # quaternion from rel_R
    from scipy.spatial.transform import Rotation
    q = Rotation.from_matrix(rel_R).as_quat()  # x,y,z,w
    qwxyz = [q[3], q[0], q[1], q[2]]
    print(f"  rel_quat(wxyz) = [{qwxyz[0]:+.5f}, {qwxyz[1]:+.5f}, {qwxyz[2]:+.5f}, {qwxyz[3]:+.5f}]")
