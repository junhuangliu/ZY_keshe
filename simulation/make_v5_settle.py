# -*- coding: utf-8 -*-
"""Wrap the rebuilt v5 movable model in the approved settle pose: root_fix quat/pos
so the chassis lies flat on the ground, matching the previously approved static look.
"""
import os, re, shutil, multiprocessing

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5.xml"
DST = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf\CheLiang_v5_settle.xml"

ROOT_QUAT = "0.65180 0.74566 0.13837 0.00000"
ROOT_POS = "-0.020982 0.025131 0.219266"

def main():
    txt = open(SRC, encoding="utf-8").read()
    # The root base_link body is the first <body name="base_link" ...> under worldbody.
    # Wrap it in a root_fix body carrying the approved orientation/translation.
    txt = txt.replace(
        '<body name="base_link" pos="0 0 0">',
        f'<body name="root_fix" pos="{ROOT_POS}" quat="{ROOT_QUAT}">\n'
        f'    <body name="base_link" pos="0 0 0">',
        1)
    # Need to close the added root_fix body: find the end of base_link's block.
    # Easiest: the worldbody closes with </body>\n  </worldbody>. Insert one more </body>
    # right before the final </worldbody>.
    txt = txt.replace("  </worldbody>", "    </body>\n  </worldbody>", 1)
    open(DST, "w", encoding="utf-8").write(txt)
    print("wrote", DST)

if __name__ == "__main__":
    multiprocessing.freeze_support()
    main()
