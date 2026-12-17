# -*- coding: utf-8 -*-
import os, json, numpy as np, trimesh, glob
HERE = os.path.dirname(os.path.abspath(__file__))
g = json.load(open(os.path.join(HERE, "sw_graph", "CheLiang", "graph.json"), encoding="utf-8"))
assets = os.path.join(HERE, "sw_graph", "CheLiang_mjcf", "mjcf", "assets")

# 底盘主件 底盘1-1 -> DiPan1_1；找它的 stl
for c in g["components"]:
    if c["name"]=="底盘1-1":
        lk=c["link_name"]; M=np.asarray(c["world"],float).reshape(4,4)
        print("底盘1-1 world 4x4:\n", np.round(M,3))
        files=sorted(glob.glob(os.path.join(assets, lk+"*.stl")))
        for f in files:
            m=trimesh.load(f)
            ext=m.extents
            print(f"\n{os.path.basename(f)} 本地尺寸(mm) x={ext[0]*1000:.1f} y={ext[1]*1000:.1f} z={ext[2]*1000:.1f}")
            # 最薄轴 = 板面法向
            thin=np.argmin(ext)
            print("  最薄轴(板法向) =", ["X","Y","Z"][thin])
            print("  本地范围 min", np.round(m.vertices.min(0)*1000,1), "max", np.round(m.vertices.max(0)*1000,1))
