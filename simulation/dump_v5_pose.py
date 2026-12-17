import json, numpy as np, os
base = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(base, "graph.json"), encoding="utf-8"))
comps = d["components"]
W = {c["name"]: np.array(c["world"]).reshape(4, 4) for c in comps}
rows = []
for c in comps:
    T = W[c["name"]][:3, 3]
    R = W[c["name"]][:3, :3]
    rows.append((T[2], T[1], T[0], c["name"], c.get("fixed"), c.get("is_fastener")))
rows.sort()
for z, y, x, n, fx, fast in rows:
    print(f"z={z:+.3f} y={y:+.3f} x={x:+.3f}  fixed={fx} fast={fast}  {n}")
