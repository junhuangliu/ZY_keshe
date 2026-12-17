# -*- coding: utf-8 -*-
import sys, os, json
SW_DIR = r"D:\program\solidworks\SOLIDWORKS"
sys.path.insert(0, SW_DIR)
import clr
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.sldworks.dll"))
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.swconst.dll"))
import SolidWorks.Interop.sldworks as sw

sw_app = sw.SldWorks()
md = sw.IModelDoc2(sw_app.ActiveDoc)

result = {}
current = "(未分组)"
def is_folder(ftype, name):
    return ftype == "FtrFolder" and "EndTag" not in name

def walk(feat_raw):
    global current
    while feat_raw is not None:
        feat = sw.IFeature(feat_raw)
        name = feat.Name
        ftype = feat.GetTypeName2()
        if ftype == "FtrFolder":
            if "EndTag" in name:
                current = "(未分组)"
            else:
                current = name
        elif ftype == "Reference":
            result.setdefault(current, []).append(name)
        walk(feat.GetFirstSubFeature())
        feat_raw = feat.GetNextFeature()

walk(md.FirstFeature())

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "tree_groups.json"), "w", encoding="utf-8") as f:
    json.dump(result, f, ensure_ascii=False, indent=2)

for folder, parts in result.items():
    print(f"\n【{folder}】({len(parts)})")
    for p in parts:
        print("   -", p)
