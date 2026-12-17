# -*- coding: utf-8 -*-
"""
用 .NET interop（SolidWorks.Interop.sldworks.dll）读取装配体真实结构，
绕过 pywin32 动态分发拿不到类型库的问题。
"""
import os
import clr
import System

SW_DIR = r"D:\program\solidworks\SOLIDWORKS"
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.sldworks.dll"))
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.swconst.dll"))

import SolidWorks.Interop.sldworks as sld
import SolidWorks.Interop.swconst as swconst

ASM = r"D:\ProgramData\git_program\ZY_keshe\车辆.SLDASM"


def main():
    sw_type = System.Type.GetTypeFromProgID("SldWorks.Application")
    sw_obj = System.Activator.CreateInstance(sw_type)
    sw = sld.ISldWorks(sw_obj)
    sw.Visible = True
    doc = sld.IModelDoc2(sw.ActiveDoc)
    if doc is None:
        print("无活动文档")
        return
    print("=== 文档:", doc.GetTitle())

    asm = sld.IAssemblyDoc(doc)

    comps = asm.GetComponents(False)
    print(f"\n零部件数量: {comps.Length}")
    for c in comps:
        comp = sld.IComponent2(c)
        path = comp.GetPathName()
        print(f"  - {comp.Name2}  [{os.path.basename(path)}]")

    # 包围盒（米 -> mm）
    print("\n=== 零件包围盒 (mm) ===")
    for c in comps:
        comp = sld.IComponent2(c)
        try:
            part = comp.GetModelDoc2()
            if part is not None:
                box = part.GetPartBox()
                if box:
                    x0, y0, z0, x1, y1, z1 = [v * 1000 for v in box]
                    print(f"  {comp.Name2}: X[{x0:.1f},{x1:.1f}] "
                          f"Y[{y0:.1f},{y1:.1f}] Z[{z0:.1f},{z1:.1f}]")
        except Exception as e:
            print(f"  {comp.Name2} 异常: {e}")

    # 配合特征
    print("\n=== 配合 ===")
    feat = model.FirstFeature()
    while feat is not None:
        f = sld.IFeature(feat)
        tn = f.GetTypeName2()
        if "Mate" in str(tn):
            print(f"  {f.Name} ({tn})")
        feat = f.GetNextFeature()


if __name__ == "__main__":
    main()
