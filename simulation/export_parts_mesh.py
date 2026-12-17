# -*- coding: utf-8 -*-
"""
导出整装配真实外形网格（含各零件在装配体中的位置）。
- 逐零件：另存 STEP -> 镶嵌三角网格 -> 用装配变换把局部顶点映射到装配坐标
- 分组：base / upper_arm / fore_arm / wrist / gripper，另存 parts_mesh.npz
- 同时保存整装配网格 arm_meshes.npz 作为静态核对底图

变换解析（SolidWorks MathTransform.ArrayData，16 个 double）：
  前 9 个：旋转矩阵 R（行优先 3x3）；第 10~12 个：平移 t；第 13~16 个：缩放。
  装配坐标 p_a = R p_l + t。
"""
import os
import clr
import System
import numpy as np

from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

HERE = os.path.dirname(os.path.abspath(__file__))
SW_DLL = r"D:\program\solidworks\SOLIDWORKS\SolidWorks.Interop.sldworks.dll"
OUT_DIR = os.path.join(HERE, "parts_step2")
os.makedirs(OUT_DIR, exist_ok=True)

# 分组关键词（与历史一致）
BASE_KW = ["底盘", "麦轮", "轮轴", "转轴", "TXCE", "电机固定-2", "底座"]
UPPER_KW = ["大臂", "大臂电机", "减速器L43D36-1", "法兰d8D16H10D32-1", "法兰d4D10H10D22-2"]
FORE_KW = ["小臂", "减速器L43D36-2", "小臂电机", "法兰d8D16H10D32-4", "四轴电机固定2"]
WRIST_KW = ["四轴臂", "法兰d5D15", "法兰d4D10H10D22-3"]
GRIP_KW = ["DM-J4340", "五轴固定", "四轴固定", "四轴电机固定1", "法兰d4D10H10D22-1"]
MOTOR_KW = {"ZDT_X35_L40Motor.STEP-1": "fore", "ZDT_X35_L40Motor.STEP-6": "upper",
            "ZDT_X35_L40Motor.STEP-7": "fore", "ZDT_X35_L40Motor.STEP-9": "wrist",
            "ZDT_X28_L32Motor.STEP-1": "grip"}


def classify(name):
    if any(k in name for k in UPPER_KW):
        return "upper_arm"
    if any(k in name for k in FORE_KW):
        return "fore_arm"
    if any(k in name for k in WRIST_KW):
        return "wrist"
    if any(k in name for k in GRIP_KW):
        return "gripper"
    if any(k in name for k in BASE_KW):
        return "base"
    for key, grp in MOTOR_KW.items():
        if key in name:
            return grp
    return "other"


def read_triangles(path, deflection=1.5):
    reader = STEPControl_Reader()
    if reader.ReadFile(path) != 1:
        return None, None
    reader.TransferRoots()
    shape = reader.OneShape()
    BRepMesh_IncrementalMesh(shape, deflection, False, 0.3, True).Perform()
    verts, tris = [], []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        loc = TopLoc_Location()
        poly = BRep_Tool.Triangulation_s(face, loc)
        if poly is not None:
            trsf = loc.Transformation()
            nv, nt = poly.NbNodes(), poly.NbTriangles()
            pts = []
            for i in range(1, nv + 1):
                p = poly.Node(i).Transformed(trsf)
                pts.append([p.X(), p.Y(), p.Z()])
            base = len(verts)
            verts.extend(pts)
            for i in range(1, nt + 1):
                n = poly.Triangle(i).Get()
                tris.append([base + n[0] - 1, base + n[1] - 1, base + n[2] - 1])
        exp.Next()
    if not verts:
        return None, None
    return np.array(verts), np.array(tris)


def main():
    clr.AddReference(SW_DLL)
    import SolidWorks.Interop.sldworks as sld
    sw = sld.ISldWorks(System.Activator.CreateInstance(
        System.Type.GetTypeFromProgID("SldWorks.Application")))
    doc = sld.IModelDoc2(sw.ActiveDoc)
    comps = sld.IAssemblyDoc(doc).GetComponents(False)

    groups = {"base": [], "upper_arm": [], "fore_arm": [], "wrist": [],
              "gripper": [], "other": []}
    all_v, all_t = [], []
    v_off = 0
    idx = 0

    for c in comps:
        comp = sld.IComponent2(c)
        name = comp.Name2
        grp = classify(name)
        A = np.array(list(comp.Transform2.ArrayData), dtype=float)
        R = A[0:9].reshape(3, 3)
        t = A[9:12]

        # 子件零件才导出 STEP（跳过顶层空占位）
        out_step = os.path.join(OUT_DIR, f"{grp}_{idx:03d}.step")
        err, warn = 0, 0
        try:
            comp.SaveAs(out_step, 0, 1, None, err, warn)
        except Exception as e:
            print("导出失败", name, e)
            continue
        if not os.path.exists(out_step):
            continue

        v, tidx = read_triangles(out_step)
        if v is None or len(v) == 0:
            continue
        # 局部 -> 装配坐标（米）
        v = (R @ v.T).T + t
        groups[grp].append((v, tidx))
        all_v.append(v)
        all_t.append(tidx + v_off)
        v_off += len(v)
        idx += 1
        if idx % 10 == 0:
            print(f"  已处理 {idx} 个零件")

    # 合并保存
    def pack(parts):
        if not parts:
            return np.zeros((0, 3)), np.zeros((0, 3), int)
        vs, ts = [], []
        off = 0
        for v, ti in parts:
            vs.append(v)
            ts.append(ti + off)
            off += len(v)
        return np.vstack(vs), np.vstack(ts)

    save = {}
    for grp, parts in groups.items():
        v, ti = pack(parts)
        save[f"{grp}_v"] = v
        save[f"{grp}_t"] = ti
        print(f"{grp}: {len(v)} 顶点 {len(ti)} 面")

    np.savez_compressed(os.path.join(HERE, "parts_mesh.npz"), **save)

    av, at = pack(list(groups[g] for g in
                  ["base", "upper_arm", "fore_arm", "wrist", "gripper", "other"]))
    np.savez_compressed(os.path.join(HERE, "arm_meshes.npz"), v=av, t=at)
    print("整装配:", len(av), "顶点", len(at), "面")
    print("包围盒 m:", np.round(av.min(0), 3), np.round(av.max(0), 3))


if __name__ == "__main__":
    main()
