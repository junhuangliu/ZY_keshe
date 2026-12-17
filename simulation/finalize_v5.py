# -*- coding: utf-8 -*-
"""Rebuild the v5 settle model from the current build output and write a README
describing layout, controls, parameters left to tune, and how to relaunch.
"""
import os, shutil, subprocess, multiprocessing

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
MJCF_DIR = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf"
SRC = os.path.join(MJCF_DIR, "CheLiang_v5.xml")
DST = os.path.join(MJCF_DIR, "CheLiang_v5_settle.xml")
ROOT_QUAT = "0.65180 0.74566 0.13837 0.00000"
ROOT_POS = "-0.020982 0.025131 0.219266"

def settle():
    txt = open(SRC, encoding="utf-8").read()
    if 'name="root_fix"' not in txt:
        txt = txt.replace(
            '<body name="base_link" pos="0 0 0">',
            f'<body name="root_fix" pos="{ROOT_POS}" quat="{ROOT_QUAT}">\n'
            f'    <body name="base_link" pos="0 0 0">', 1)
        txt = txt.replace("  </worldbody>", "    </body>\n  </worldbody>", 1)
    open(DST, "w", encoding="utf-8").write(txt)
    print("wrote", DST)

README = r"""# v5 机械臂移动底盘 MuJoCo 仿真

## 文件
- `CheLiang_v5_settle.xml` — 当前可动模型（摆正贴地、6 个位置伺服）。
- `CheLiang_v5.xml` — build 原始输出（未套摆正位姿）。
- `CheLiang_v5.joints.yaml` — 运动链配置：底盘固定，转盘回转，大臂/小臂/四轴/腕/末端法兰依次铰接。
- `assets/` — 194 个真实零件 STL 网格。

## 启动查看器
用带依赖的 Python 运行：
```
"C:\Users\JunHuangliu\AppData\Local\Python\pythoncore-3.14-64\python.exe" view_v5_arm.py
```
弹出 MuJoCo 窗口后，左侧面板 **Actuators** 组里有 6 个滑块，对应：
1. `DiPan...JiXieBiDiZuo` — J1 转盘回转
2. `JiXieBiDiZuo...DaBi`   — J2 大臂俯仰
3. `DaBi...XiaoBi`         — J3 小臂俯仰
4. `XiaoBi...SiZhouBi`      — J4 四轴/桡转
5. `SiZhouBi...WuZhou`      — J5 腕摆
6. `WuZhou...ZDT_X28`       — J6 末端法兰转动
按 `R` 全部回零；鼠标左键旋转视角、右键平移、滚轮缩放。

## 已核对
- 9 body / 6 hinge / 194 geom / 6 伺服，加载无报错；自由落体 4000 步无 NaN，静止贴地。
- 6 条铰接轴均取自装配体同心配合（转盘回转、大/小臂俯仰、四轴、腕摆、末端法兰）。

## 待标定参数（占位值，后续按实物填）
- 连杆质量/惯量：目前沿用 SW 抽取值，未标定。
- 伺服：`kp=50, kv=1`，`forcerange=-10 10`，关节限位 `±π`，均为占位。
- 底盘为固定基座，麦轮未做地面滚动驱动；轮轴对齐暂未调整（按之前要求搁置）。

## 改装配体后重建
1. 重新抽取 graph（sw2robot extract）；
2. 改 `CheLiang_v5.joints.yaml` 的 parent/child/axis_dir/axis_point；
3. 运行 `build_v5.py`，再运行 `make_v5_settle.py` 套摆正位姿；
4. 启动 `view_v5_arm.py` 查看。
"""

if __name__ == "__main__":
    multiprocessing.freeze_support()
    settle()
    open(os.path.join(HERE, "README_v5.md"), "w", encoding="utf-8").write(README)
    print("README wrote")
