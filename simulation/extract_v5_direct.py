# -*- coding: utf-8 -*-
"""绕过 extract() 的双重 job-lock 包装：手动建 SW 会话，只取一次锁，跑抽取体。
"""
import os, sys, time, traceback
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from sw2robot.exporter import export as E
from sw2robot.exporter.swcom import SolidWorks, solidworks_job_lock

ASM = r"D:\ProgramData\git_program\ZY_keshe\车辆_copy.SLDASM"
OUT = os.path.join(HERE, "sw_graph", "CheLiang_v5")
ROBOT = "CheLiang_v5"

def say(msg):
    print("[extract]", msg, flush=True)

assembly_path = os.path.abspath(ASM)
robot_name, pkg_dir = E._pkg_paths(assembly_path, OUT, ROBOT)
meshes_dir = os.path.join(pkg_dir, "meshes")
os.makedirs(meshes_dir, exist_ok=True)

t0 = time.time()
try:
    with solidworks_job_lock(progress=say):
        sw = SolidWorks(visible=False)
        try:
            with sw.api_batch():
                E._extract_into(sw, assembly_path, pkg_dir, meshes_dir,
                                robot_name, say, configuration=None,
                                scan_part_frames=False)
        finally:
            sw.shutdown()
    print("DONE in", round(time.time() - t0, 1), "s ->", pkg_dir)
except BaseException:
    traceback.print_exc()
    raise
