# -*- coding: utf-8 -*-
"""
把导出的 STEP 零件镶嵌成三角网格（降采样），按连杆分组合并，保存为 npz。
网格坐标为零件局部坐标（mm），渲染时按连杆关节变换装配。
"""
import os
import glob
import numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

HERE = os.path.dirname(os.path.abspath(__file__))
STEP_DIR = os.path.join(HERE, "parts_step")
OUT = os.path.join(HERE, "arm_meshes.npz")

GROUPS = ["base", "upper_arm", "fore_arm", "wrist", "gripper"]


def read_triangles(path, deflection=1.5):
    """读取 STEP，镶嵌后返回 (顶点 Nx3, 面 Mx3)。"""
    reader = STEPControl_Reader()
    if reader.ReadFile(path) != 1:
        return None, None
    reader.TransferRoots()
    shape = reader.OneShape()
    mesh = BRepMesh_IncrementalMesh(shape, deflection, False, 0.3, True)
    mesh.Perform()

    verts, tris = [], []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        loc = TopLoc_Location()
        poly = BRep_Tool.Triangulation_s(face, loc)
        if poly is None:
            exp.Next()
            continue
        trsf = loc.Transformation()
        nt = poly.NbTriangles()
        nv = poly.NbNodes()
        # 节点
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


def simplify(verts, tris, target=6000):
    """简单降采样：面数过多时按步长抽稀（保持拓扑大致）。"""
    if len(tris) <= target:
        return verts, tris
    step = max(1, len(tris) // target)
    tris = tris[::step]
    # 重映射顶点
    used = np.unique(tris)
    remap = {old: i for i, old in enumerate(used)}
    verts = verts[used]
    tris = np.vectorize(remap.get)(tris)
    return verts, tris


def main():
    data = {}
    for grp in GROUPS:
        files = sorted(glob.glob(os.path.join(STEP_DIR, f"{grp}_*.step")))
        all_v, all_t = [], []
        v_off = 0
        for f in files:
            v, t = read_triangles(f)
            if v is None:
                continue
            v, t = simplify(v, t)
            all_v.append(v)
            all_t.append(t + v_off)
            v_off += len(v)
            print(f"  {os.path.basename(f)}: {len(v)} 顶点 {len(t)} 面")
        if all_v:
            data[f"{grp}_v"] = np.vstack(all_v)
            data[f"{grp}_t"] = np.vstack(all_t)
            print(f"{grp}: 合计 {len(data[grp+'_v'])} 顶点 {len(data[grp+'_t'])} 面")
    np.savez_compressed(OUT, **data)
    print("保存:", OUT)


if __name__ == "__main__":
    main()
