# -*- coding: utf-8 -*-
import os, sys, multiprocessing
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
CFG = os.path.join(PKG, "CheLiang_v5.joints.yaml")

def main():
    from sw2robot.exporter.build import build
    build(PKG, config_path=CFG, base_hint="底盘1-1",
          mujoco=True, mujoco_fixed_base=True,
          mujoco_actuator='position', mujoco_kp=50.0,
          collision='copy', check_geometry=True, visual_format='dae')
    print("BUILD DONE ->", PKG)

if __name__ == "__main__":
    multiprocessing.freeze_support()
    main()
