# -*- coding: utf-8 -*-
import os, json
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))

# 历史沿用的分组关键词（来自之前手工分组 parts_mesh.npz 时的归类）
GROUPS = {
 "base(底盘/座)": ["底盘","麦轮","轮轴","转轴","TXCE","电机固定-2","底座"],
 "upper_arm(大臂)": ["大臂","大臂电机","减速器L43D36-1","法兰d8D16H10D32-1","法兰d4D10H10D22-2","ZDT_X35_L40Motor.STEP-6"],
 "fore_arm(小臂)": ["小臂","减速器L43D36-2","小臂电机","法兰d8D16H10D32-4","四轴电机固定2","ZDT_X35_L40Motor.STEP-7"],
 "wrist(腕部)": ["四轴臂","法兰d5D15","法兰d4D10H10D22-3","ZDT_X35_L40Motor.STEP-9"],
 "gripper(末端/夹爪)": ["DM-J4340","五轴固定","四轴固定","四轴电机固定1","法兰d4D10H10D22-1","ZDT_X28_L32Motor"],
}

def grp(name):
    hit=[k for k,kws in GROUPS.items() if any(kw in name for kw in kws)]
    return hit[0] if hit else "??未归类"

for c in g["components"]:
    print(f"{grp(c['name']):<16} | {c['name']}")
