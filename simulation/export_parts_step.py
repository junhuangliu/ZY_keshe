# -*- coding: utf-8 -*-
"""
从真实装配体导出机械臂各连杆零件的 STEP（中间格式），供仿真渲染镶嵌网格。
通过 SolidWorks COM 按零件名导出对应 STEP。
"""
import os
import clr
import System

SW_DIR = r"D:\program\solidworks\SOLIDWORKS"
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.sldworks.dll"))
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.swconst.dll"))
import SolidWorks.Interop.sldworks as sld

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts_step")
os.makedirs(OUT, exist_ok=True)

# 零件名关键词 -> 导出文件名（按连杆分组）
GROUPS = {
    "base": ["机械臂底座", "机械臂底座固定"],
    "upper_arm": ["大臂2_1", "大臂2_2", "大臂电机固定", "减速器", "法兰d8D16", "法兰d4D10H10D22-2"],
    "fore_arm": ["小臂_1", "小臂-2", "小臂电机固定", "四轴电机固定2"],
    "wrist": ["四轴臂-2", "四轴臂2-1", "法兰d5D15", "法兰d4D10H10D22-3"],
    "gripper": ["DM-J4340", "五轴固定", "四轴固定", "四轴电机固定1", "法兰d4D10H10D22-1"],
}


def main():
    sw = sld.ISldWorks(System.Activator.CreateInstance(
        System.Type.GetTypeFromProgID("SldWorks.Application")))
    d = sld.IModelDoc2(sw.ActiveDoc)
    comps = sld.IAssemblyDoc(d).GetComponents(False)

    exported = {k: [] for k in GROUPS}
    for c in comps:
        comp = sld.IComponent2(c)
        name = comp.Name2
        if "/" in name:
            continue
        for grp, keys in GROUPS.items():
            if any(k in name for k in keys):
                exported[grp].append(comp)
                break

    for grp, comps_g in exported.items():
        if not comps_g:
            print(f"  {grp}: 无零件")
            continue
        # 把该组零件主体合并导出：逐个保存为 STEP
        for i, comp in enumerate(comps_g):
            try:
                path = comp.GetPathName()
                if not path or not os.path.exists(path):
                    continue
                part = sld.IModelDoc2(comp.GetModelDoc2())
                if part is None:
                    continue
                out = os.path.join(OUT, f"{grp}_{i}.step")
                # 另存为 STEP
                errs = System.Int32(0)
                warns = System.Int32(0)
                part.Extension.SaveAs(out, 0, 1, None, errs, warns)
                print(f"  {grp}: {os.path.basename(path)} -> {os.path.basename(out)}")
            except Exception as e:
                print(f"  {grp} 导出异常: {e}")


if __name__ == "__main__":
    main()
