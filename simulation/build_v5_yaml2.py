# -*- coding: utf-8 -*-
"""Build the kinematic chain explicitly. Standard 5-DOF arm:
J1 base turntable, J2 shoulder(大臂), J3 elbow(小臂), J4 forearm roll(四轴/桡),
J5 wrist(五轴). Per SW folder:
  小臂(XiaoBi) -> J3 link; 桡关节 folder = J4 rolling body; 腕关节 folder = J5; 顶部法兰轴 = end tool.
The real J4 output rotor per v4 static tree = SiZhouGuDing_3 (四轴固定-3) carrying
its arm2-1, gb-5, FaLand5, and the WuZhouGuDing_1 (五轴固定-1) subtree.
J5 rotor = WuZhouGuDing_1 carrying FaLand4-3; ZDT_X28 motor(顶部法兰轴) is the end tool.
Rewrite the yaml active chain and fixed parents accordingly; axis taken from the
concentric mate that links the previous link to this rotor on shaft A.
"""
import json, os, re, collections
PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
groups = json.load(open(os.path.join(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json"),encoding="utf-8"))
grp = {it:g for g,items in groups.items() for it in items}
d = json.load(open(os.path.join(PKG,"graph.json"),encoding="utf-8"))
comps={c["name"]:c for c in d["components"]}
adj=collections.defaultdict(list)
for e in d["edges"]:
    adj[e["a"]].append(e); adj[e["b"]].append(e)

def mate_axis(a,b):
    for e in adj[a]:
        o=e["b"] if e["a"]==a else e["a"]
        if o==b and e.get("axis_dir"):
            return e["axis_dir"], e.get("axis_point")
    return None,None

# approved active chain (parent -> child), axis from named concentric mate pair
chain = [
    ("底盘1-1", "机械臂底座-1", "底盘1-1", "机械臂底座-1"),
    ("机械臂底座-1", "大臂2_1-1", "机械臂底座固定_1-1", "大臂2_2-2"),
    ("大臂2_1-1", "小臂_1-1", "大臂2_1-1", "小臂_1-1"),
    # J4: 小臂(定子) -> 四轴固定-3(转子, real moving part)
    ("小臂_1-1", "四轴固定-3", "四轴臂-2", "四轴固定-3"),
    # J5: 四轴固定-3(定子) -> 五轴固定-1(转子)
    ("四轴固定-3", "五轴固定-1", "四轴臂-2", "五轴固定-1"),
    # end tool fixed to 五轴固定-1
    ("五轴固定-1", "ZDT_X28_L32Motor.STEP-1", "五轴固定-1", "ZDT_X28_L32Motor.STEP-1"),
]
active=[]
seen={"底盘1-1"}
for p,c,ma,mb in chain:
    ax,pt=mate_axis(ma,mb)
    active.append({"parent":p,"child":c,"type":"revolute","axis_dir":ax,"axis_point":pt,
                   "lower":-3.14159,"upper":3.14159})
    seen.add(c)

# fixed parent: same-group component already in chain; else group anchor
anchor = {"底盘":"底盘1-1","中轴转盘":"机械臂底座-1","大臂":"大臂2_1-1","小臂":"小臂_1-1",
          "腕关节":"五轴固定-1","桡关节":"四轴固定-3","顶部法兰轴":"ZDT_X28_L32Motor.STEP-1"}
fixed=[]
for n in comps:
    if n in seen: continue
    g=grp.get(n)
    par=None
    for e in adj[n]:
        o=e["b"] if e["a"]==n else e["a"]
        if grp.get(o)==g and o in seen: par=o; break
    par=par or anchor.get(g,"底盘1-1")
    fixed.append({"parent":par,"child":n,"type":"fixed"})

def fmt(v):
    return "["+", ".join(f"{x:.9g}" for x in v)+"]" if isinstance(v,list) else str(v)
lines=["# v5 kinematic tree -- base chassis fixed, turntable revolute, arm chain below.",
       "base: 底盘1-1","no_expand:"]
stems={os.path.splitext(os.path.basename(c["part_path"]))[0] for c in comps.values() if c["is_subassembly"]}
for s in sorted(stems): lines.append(f"  - {s}")
lines.append("joints:")
for r in active:
    lines += [f"  - parent: {r['parent']}", f"    child:  {r['child']}", "    type:   revolute"]
    if r["axis_dir"]: lines.append(f"    axis_dir: {fmt(r['axis_dir'])}")
    if r["axis_point"]: lines.append(f"    axis_point: {fmt(r['axis_point'])}")
    lines += [f"    lower: {r['lower']}", f"    upper: {r['upper']}"]
for r in fixed:
    lines += [f"  - parent: {r['parent']}", f"    child:  {r['child']}", "    type:   fixed"]
out=os.path.join(PKG,"CheLiang_v5.joints.yaml")
open(out,"w",encoding="utf-8").write("\n".join(lines)+"\n")
print("wrote",out,"active",len(active),"fixed",len(fixed))
for r in active:
    print("REV",r["parent"],"->",r["child"],"axis=",r["axis_dir"],"pt=",r["axis_point"])
