# -*- coding: utf-8 -*-
"""
读取整装配体 STEP，镶嵌成网格并按空间位置分组，导出 arm_meshes.npz。
整装配 STEP 已带真实装配位姿，可直接渲染核对。
"""
import os
import numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = os.path.join(HERE, "assembly_full.step")
OUT = os.path.join(HERE, "arm_meshes.npz")


def read_triangles(path, deflection=2.0):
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
    return np.array(verts), np.array(tris)


def main():
    v, t = read_triangles(STEP)
    if v is None:
        print("读取失败")
        return
    v = v / 1000.0  # 源为毫米，统一换算为米存储
    print(f"整装配: {len(v)} 顶点 {len(t)} 面")
    print("包围盒 m:", np.round(v.min(0), 3), np.round(v.max(0), 3))
    np.savez_compressed(OUT, v=v, t=t)
    print("保存:", OUT)


if __name__ == "__main__":
    main()
