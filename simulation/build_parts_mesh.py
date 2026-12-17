# -*- coding: utf-8 -*-
"""
把导出的顶层零件 STEP 逐个镶嵌，用装配变换映射到装配坐标，按连杆分组保存。
变换：ArrayData 前 9 = R(3x3 行优先)，10~12 = t；p_a = R p_l + t。
"""
import os
import glob
import numpy as np
import clr
import System

from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

HERE = os.path.dirname(os.path.abspath(__file__))
STEP_DIR = os.path.join(HERE, "parts_step3")
SW_DLL = r"D:\program\solidworks\SOLIDWORKS\SolidWorks.Interop.sldworks.dll"

UPPER_KW = ["大臂", "大臂电机", "减速器L43D36-1", "法兰d8D16H10D32-1", "法兰d4D10H10D22-2",
            "ZDT_X35_L40Motor.STEP-6"]
FORE_KW = ["小臂", "减速器L43D36-2", "小臂电机", "法兰d8D16H10D32-4", "四轴电机固定2",
           "ZDT_X35_L40Motor.STEP-7"]
WRIST_KW = ["四轴臂", "法兰d5D15", "法兰d4D10H10D22-3", "ZDT_X35_L40Motor.STEP-9"]
GRIP_KW = ["DM-J4340", "五轴固定", "四轴固定", "四轴电机固定1", "法兰d4D10H10D22-1",
           "ZDT_X28_L32Motor"]
BASE_KW = ["底盘", "麦轮", "轮轴", "转轴", "TXCE", "电机固定-2", "底座",
           "ZDT_X35_L40Motor.STEP-1", "ZDT_X35_L40Motor.STEP-2", "ZDT_X35_L40Motor.STEP-3",
           "ZDT_X35_L40Motor.STEP-4", "ZDT_X35_L40Motor.STEP-8"]


def classify(name):
    for kw, grp in [(UPPER_KW, "upper_arm"), (FORE_KW, "fore_arm"),
                     (WRIST_KW, "wrist"), (GRIP_KW, "gripper"), (BASE_KW, "base")]:
        if any(k in name for k in kw):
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

    transforms = {}
    for c in comps:
        comp = sld.IComponent2(c)
        if "/" in comp.Name2:
            continue
        A = np.array(list(comp.Transform2.ArrayData), dtype=float)
        transforms[comp.Name2] = (A[0:9].reshape(3, 3), A[9:12])

    groups = {"base": [], "upper_arm": [], "fore_arm": [], "wrist": [],
              "gripper": [], "other": []}
    for step in sorted(glob.glob(os.path.join(STEP_DIR, "*.step"))):
        fname = os.path.splitext(os.path.basename(step))[0]
        # STEP 文件名由组件名替换 '/' 得到；在 transforms 里匹配前缀
        if fname not in transforms:
            # 按匹配名兜底
            match = [k for k in transforms if k.replace("/", "_") == fname]
            if not match:
                print("跳过(无变换):", fname)
                continue
            R, t = transforms[match[0]]
        else:
            R, t = transforms[fname]
        v, ti = read_triangles(step)
        if v is None or len(v) == 0:
            print("空网格:", fname)
            continue
        # 组件另存的 STEP 已在装配坐标系（几何为装配位姿），不再叠加变换
        grp = classify(fname)
        groups[grp].append((v, ti))
        print(f"{grp:<11} {fname:<34} {len(v)} 顶点")

    def pack(parts):
        if not parts:
            return np.zeros((0, 3)), np.zeros((0, 3), int)
        vs, ts, off = [], [], 0
        for v, t in parts:
            vs.append(v)
            ts.append(t + off)
            off += len(v)
        return np.vstack(vs), np.vstack(ts)

    save = {}
    for grp, parts in groups.items():
        v, ti = pack(parts)
        save[f"{grp}_v"] = v
        save[f"{grp}_t"] = ti
        print(f"{grp}: {len(v)} 顶点 {len(ti)} 面")
    np.savez_compressed(os.path.join(HERE, "parts_mesh.npz"), **save)

    av, at = pack([p for g in groups for p in groups[g]])
    np.savez_compressed(os.path.join(HERE, "arm_meshes.npz"), v=av, t=at)
    print("整装配:", len(av), "顶点", len(at), "面")
    print("包围盒 m:", np.round(av.min(0), 3), np.round(av.max(0), 3))


if __name__ == "__main__":
    main()
