# -*- coding: utf-8 -*-
"""
读取项目目录下的 STEP/STP 文件，提取每个实体的包围盒、重心、尺寸，
用于判断机械臂各连杆的长度与关节位置。
"""
import os
import glob
import numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

PROJ = r"D:\ProgramData\git_program\ZY_keshe"


def shape_bbox(shape):
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box)
    if box.IsVoid():
        return None
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    return dict(xmin=xmin, xmax=xmax, ymin=ymin, ymax=ymax,
                zmin=zmin, zmax=zmax,
                size=(xmax - xmin, ymax - ymin, zmax - zmin),
                center=((xmin + xmax) / 2, (ymin + ymax) / 2, (zmin + zmax) / 2))


def read_step(path):
    reader = STEPControl_Reader()
    status = reader.ReadFile(path)
    if status != 1:
        return None, f"read status={status}"
    reader.TransferRoots()
    shape = reader.OneShape()
    return shape, None


def main():
    files = sorted(glob.glob(os.path.join(PROJ, "*.STEP")) +
                  glob.glob(os.path.join(PROJ, "*.step")) +
                  glob.glob(os.path.join(PROJ, "*.STP")) +
                  glob.glob(os.path.join(PROJ, "*.stp")))
    print(f"STEP files: {len(files)}")
    for f in files:
        shape, err = read_step(f)
        name = os.path.basename(f)
        if err:
            print(f"  {name}: {err}")
            continue
        # count solids
        exp = TopExp_Explorer(shape, TopAbs_SOLID)
        n = 0
        boxes = []
        while exp.More():
            n += 1
            b = shape_bbox(exp.Current())
            if b:
                boxes.append(b)
            exp.Next()
        if boxes:
            sizes = np.array([b["size"] for b in boxes])
            centers = np.array([b["center"] for b in boxes])
            print(f"\n== {name}")
            print(f"  solids={n}, bbox-size max=({sizes[:,0].max():.1f}, {sizes[:,1].max():.1f}, {sizes[:,2].max():.1f}) mm")
            print(f"  center=({centers[:,0].mean():.1f}, {centers[:,1].mean():.1f}, {centers[:,2].mean():.1f})")
            for b in boxes:
                print(f"    size=({b['size'][0]:.1f},{b['size'][1]:.1f},{b['size'][2]:.1f}) center=({b['center'][0]:.1f},{b['center'][1]:.1f},{b['center'][2]:.1f})")


if __name__ == "__main__":
    main()
