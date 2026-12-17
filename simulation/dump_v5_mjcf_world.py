# -*- coding: utf-8 -*-
import mujoco, numpy as np, json, os
XML = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_static.xml"
m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
out = []
for b in range(m.nbody):
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    out.append(dict(id=int(b), name=nm, parent=int(m.body_parentid[b]),
                    xpos=[round(float(v),6) for v in d.xpos[b]],
                    xquat=[round(float(v),6) for v in d.xquat[b]]))
for r in out:
    print(r["id"], r["parent"], r["name"], "p=", r["xpos"])
os.makedirs(r"D:\ProgramData\git_program\ZY_keshe\simulation\v5_state", exist_ok=True)
json.dump(out, open(r"D:\ProgramData\git_program\ZY_keshe\simulation\v5_state\body_world.json","w",encoding="utf-8"), ensure_ascii=False, indent=1)
