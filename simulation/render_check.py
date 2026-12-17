# -*- coding: utf-8 -*-
"""
渲染分组真实网格静态核对图（不同连杆配色），确认装配位姿正确。
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HERE = os.path.dirname(os.path.abspath(__file__))
NPZ = os.path.join(HERE, "parts_mesh.npz")

COLORS = {"base": "#8a8f98", "upper_arm": "#4f86c6", "fore_arm": "#6fb387",
          "wrist": "#e0a94a", "gripper": "#c0504d", "other": "#c9c9c9"}
GROUPS = ["base", "upper_arm", "fore_arm", "wrist", "gripper", "other"]


def main():
    d = np.load(NPZ)
    fig = plt.figure(figsize=(13, 8))
    ax = fig.add_subplot(111, projection="3d")
    allv = []
    for g in GROUPS:
        v, t = d[f"{g}_v"], d[f"{g}_t"]
        if len(v) == 0:
            continue
        allv.append(v)
        tris = v[t[::2]]
        pc = Poly3DCollection(tris, facecolor=COLORS[g], edgecolor="none",
                              alpha=0.92, label=g)
        ax.add_collection3d(pc)
    v = np.vstack(allv)
    ctr = v.mean(0)
    span = (v.max(0) - v.min(0)).max()
    ax.set_xlim(ctr[0]-span/2, ctr[0]+span/2)
    ax.set_ylim(ctr[1]-span/2, ctr[1]+span/2)
    ax.set_zlim(ctr[2]-span/2, ctr[2]+span/2)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=18, azim=-70)
    ax.legend(loc="upper left")
    ax.set_title("分组真实外形核对（灰=底座/底盘 蓝=大臂 绿=小臂 橙=腕 红=夹爪）")
    fig.savefig(os.path.join(HERE, "assembly_check.png"), dpi=120)
    plt.close(fig)

    # 单独出机械臂（去掉 base 麦轮/底盘）的近景，方便核对臂体
    d2 = d
    fig2 = plt.figure(figsize=(12, 8))
    ax2 = fig2.add_subplot(111, projection="3d")
    arm_v = []
    for g in ["upper_arm", "fore_arm", "wrist", "gripper", "other"]:
        v, t = d2[f"{g}_v"], d2[f"{g}_t"]
        if len(v) == 0:
            continue
        arm_v.append(v)
        ax2.add_collection3d(Poly3DCollection(v[t[::2]], facecolor=COLORS[g],
                                             edgecolor="none", alpha=0.95))
    arm_v = np.vstack(arm_v)
    c2 = arm_v.mean(0)
    s2 = (arm_v.max(0) - arm_v.min(0)).max()
    ax2.set_xlim(c2[0]-s2/2, c2[0]+s2/2)
    ax2.set_ylim(c2[1]-s2/2, c2[1]+s2/2)
    ax2.set_zlim(c2[2]-s2/2, c2[2]+s2/2)
    ax2.set_box_aspect((1, 1, 1))
    ax2.view_init(elev=18, azim=-70)
    ax2.set_title("机械臂臂体近景核对")
    fig2.savefig(os.path.join(HERE, "arm_check.png"), dpi=120)
    plt.close(fig2)
    print("包围盒 m:", np.round(v.min(0), 3), np.round(v.max(0), 3))
    print("静态核对图已保存")


if __name__ == "__main__":
    main()
