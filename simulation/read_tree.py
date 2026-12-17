# -*- coding: utf-8 -*-
import sys, os
SW_DIR = r"D:\program\solidworks\SOLIDWORKS"
sys.path.insert(0, SW_DIR)
import clr
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.sldworks.dll"))
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.swconst.dll"))
import SolidWorks.Interop.sldworks as sw

sw_app = sw.SldWorks()
raw = sw_app.ActiveDoc
if raw is None:
    print("无活动文档"); sys.exit()
md = sw.IModelDoc2(raw)
print("文档:", md.GetTitle())

tree = []
def walk(feat_raw, depth, group_path):
    while feat_raw is not None:
        feat = sw.IFeature(feat_raw)
        fname = feat.Name
        ftype = feat.GetTypeName2()
        newpath = group_path + [fname]
        tree.append((depth, fname, ftype, "/".join(group_path)))
        try:
            sub = feat.GetFirstChildFeature()
            if sub is not None:
                walk(sub, depth+1, newpath)
        except Exception:
            pass
        feat_raw = feat.GetNextFeature()

walk(md.FirstFeature(), 0, [])
for depth, fname, ftype, gpath in tree:
    print("  "*depth + f"[{ftype}] {fname}  <{gpath}>")
