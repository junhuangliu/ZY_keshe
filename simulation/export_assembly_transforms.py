# -*- coding: utf-8 -*-
"""
导出装配体中各连杆网格，并保存：
- 每组网格顶点/面（零件局部坐标，mm）
- 每组在装配体中的原始 4x4 齐次变换（R 列向量 + 平移，米）
- 每组局部包围盒中心（用于把网格平移到关节原点对齐）
"""
import os
import glob
import numpy as np
import clr
import System

SW_DIR = r"D:\program\solidworks\SOLIDWORKS"
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.sldworks.dll"))
clr.AddReference(os.path.join(SW_DIR, "SolidWorks.Interop.swconst.dll"))
import SolidWorks.Interop.sldworks as sld

HERE = os.path.dirname(os.path.abspath(__file__))
STEP_DIR = os.path.join(HERE, "parts_step")
OUT = os.path.join(HERE, "arm_meshes.npz")

GROUPS = {
    "base": ["机械臂底座", "机械臂底座固定"],
    "upper_arm": ["大臂2_1", "大臂2_2", "大臂电机固定", "减速器", "法兰d8D16", "法兰d4D10H10D22-2"],
    "fore_arm": ["小臂_1", "小臂-2", "小臂电机固定", "四轴电机固定2"],
    "wrist": ["四轴臂-2", "四轴臂2-1", "法兰d5D15", "法兰d4D10H10D22-3"],
    "gripper": ["DM-J4340", "五轴固定", "四轴固定", "四轴电机固定1", "法兰d4D10H10D22-1"],
}


def get_transform(comp):
    g = comp.Transform2.IGetData2()
    R = np.array([list(v.ArrayData) for v in g[:3]])
    t = np.array(list(g[3].ArrayData))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def main():
    sw = sld.ISldWorks(System.Activator.CreateInstance(
        System.Type.GetTypeFromProgID("SldWorks.Application")))
    d = sld.IModelDoc2(sw.ActiveDoc)
    comps = sld.IAssemblyDoc(d).GetComponents(False)

    comp_by_name = {}
    for c in comps:
        comp = sld.IComponent2(c)
        if "/" not in comp.Name2:
            comp_by_name[comp.Name2] = comp

    from build_meshes import read_triangles, simplify
    data = {}
    for grp, keys in GROUPS.items():
        files = sorted(glob.glob(os.path.join(STEP_DIR, f"{grp}_*.step")))
        all_v, all_t, off = [], [], 0
        for f in files:
            v, t = read_triangles(f)
            if v is None:
                continue
            v, t = simplify(v, t)
            all_v.append(v)
            all_t.append(t + off)
            off += len(v)
        if all_v:
            data[f"{grp}_v"] = np.vstack(all_v)
            data[f"{grp}_t"] = np.vstack(all_t)
            print(f"{grp}: {len(data[grp+'_v'])} 顶点 {len(data[grp+'_t'])} 面")

    for grp, keys in GROUPS.items():
        for name, comp in comp_by_name.items():
            if any(k in name for k in keys):
                T = get_transform(comp)
                data[f"{grp}_T"] = T
                # 装配系包围盒中心（米）
                box = np.array(list(comp.GetBox(False, False)))
                ctr = ((box[:3] + box[3:]) / 2)
                data[f"{grp}_ctr"] = ctr
                print(f"{grp} 参考: {name}  中心(mm)={np.round(ctr*1000,1)}")
                break

    np.savez_compressed(OUT, **data)
    print("保存:", OUT)


if __name__ == "__main__":
    main()
