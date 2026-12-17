# -*- coding: utf-8 -*-
"""从 车辆_copy.SLDASM 重新抽取 graph.json（SW COM），输出到 sw_graph/CheLiang_v5。
复用已保存的 tree_groups.json 部位分组；抽取后由 build 按分组重建 MJCF。
"""
import os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from sw2robot.exporter.extract import extract

ASM = r"D:\ProgramData\git_program\ZY_keshe\车辆_copy.SLDASM"
OUT = os.path.join(HERE, "sw_graph", "CheLiang_v5")
os.makedirs(OUT, exist_ok=True)

t0 = time.time()
def progress(msg):
    print("[progress]", msg, flush=True)

extract(ASM, out_dir=OUT, robot_name="CheLiang_v5", visible=False,
        progress=progress, scan_part_frames=False)
print("DONE extract in", round(time.time() - t0, 1), "s ->", OUT)
