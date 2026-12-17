# -*- coding: utf-8 -*-
"""
从真实装配体提取机械臂连杆/关节零件的外形尺寸与装配位置，
输出 arm_parts_layout.csv（局部包围盒 mm + 装配平移 mm），用于核对仿真连杆长度。
"""
import os
import csv
import clr
import System
import numpy as np

SW_DIR = r"D:\program\solidworks\SOLIDWORKS"
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.sldworks.dll"))
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.swconst.dll"))
import SolidWorks.Interop.sldworks as sld

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm_parts_layout.csv")

KEEP = ["臂", "底座", "法兰", "减速器", "S3M", "DM-J4340", "X28", "四轴", "五轴"]
DROP = ["底盘", "麦轮", "轮轴", "转轴垫片", "TXCE", "电机固定-2"]


def walk_bodies(comp):
    out = []
    groups = comp.GetBodies3(0)
    if groups is None:
        return out
    for grp in groups:
        if grp is None:
            continue
        for b in grp:
            if hasattr(b, "Length"):
                for bb in b:
                    out.append(bb)
            else:
                out.append(b)
    return out


def main():
    sw = sld.ISldWorks(System.Activator.CreateInstance(
        System.Type.GetTypeFromProgID("SldWorks.Application")))
    d = sld.IModelDoc2(sw.ActiveDoc)
    comps = sld.IAssemblyDoc(d).GetComponents(False)

    rows = []
    for c in comps:
        comp = sld.IComponent2(c)
        name = comp.Name2
        if "/" in name:
            continue
        path = os.path.basename(comp.GetPathName())
        if not any(k in name or k in path for k in KEEP):
            continue
        if any(k in name or k in path for k in DROP):
            continue
        boxes = []
        for b in walk_bodies(comp):
            try:
                body = sld.IBody2(b)
                bb = body.GetBodyBox()
                if bb:
                    boxes.append(np.array(list(bb)) * 1000)
            except Exception:
                pass
        if not boxes:
            continue
        boxes = np.array(boxes)
        lo = boxes[:, 0:3].min(0)
        hi = boxes[:, 3:6].max(0)
        ext = hi - lo
        tr = list(comp.Transform2.ArrayData)
        t = np.array(tr[3:6]) * 1000
        rows.append({
            "name": name, "file": path,
            "len_x": round(ext[0], 1), "len_y": round(ext[1], 1),
            "len_z": round(ext[2], 1),
            "asm_x": round(t[0], 1), "asm_y": round(t[1], 1), "asm_z": round(t[2], 1),
        })

    rows.sort(key=lambda r: (r["asm_z"], r["asm_y"]))
    with open(OUT, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"写入 {len(rows)} 个零件 -> {OUT}")
    for r in rows:
        print(f"  {r['name']:<24} 外形({r['len_x']:6.1f},{r['len_y']:6.1f},{r['len_z']:6.1f}) "
              f"装配({r['asm_x']:7.1f},{r['asm_y']:7.1f},{r['asm_z']:7.1f})")


if __name__ == "__main__":
    main()
