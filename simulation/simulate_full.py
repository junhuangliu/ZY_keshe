# -*- coding: utf-8 -*-
"""
渲染整装配真实网格（静态核对姿态）+ 按关节运动学驱动的网格动画。
整装配 STEP 已带真实装配位姿；动画时把网格按连杆分组挂到运动学骨架上。
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import imageio.v2 as imageio

from arm_model import plan_pick_place, JOINT_LIMITS

HERE = os.path.dirname(os.path.abspath(__file__))
MESH = os.path.join(HERE, "arm_meshes.npz")

# 分组配色（与历史一致）
COLORS = {
    "base": "#8a8f98", "upper_arm": "#4f86c6", "fore_arm": "#6fb387",
    "wrist": "#e0a94a", "gripper": "#c0504d", "other": "#b8b8b8",
}


def load_full():
    d = np.load(MESH)
    return d["v"], d["t"]


def render_static(v, t, out_png, stride=2):
    fig = plt.figure(figsize=(13, 8))
    ax = fig.add_subplot(111, projection="3d")
    tris = v[t[::stride]]
    pc = Poly3DCollection(tris, facecolor="#7fa8c9", edgecolor="none", alpha=0.92)
    ax.add_collection3d(pc)
    ctr = v.mean(0)
    span = (v.max(0) - v.min(0)).max()
    ax.set_xlim(ctr[0]-span/2, ctr[0]+span/2)
    ax.set_ylim(ctr[1]-span/2, ctr[1]+span/2)
    ax.set_zlim(ctr[2]-span/2, ctr[2]+span/2)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=24, azim=-58)
    ax.set_title("装配体真实外形（静态核对）")
    fig.savefig(out_png, dpi=120)
    plt.close(fig)


def main():
    v, t = load_full()
    v *= 1000.0  # m -> mm
    print("网格:", len(v), "顶点", len(t), "面；包围盒 mm:",
          np.round(v.min(0), 1), np.round(v.max(0), 1))
    render_static(v, t, os.path.join(HERE, "assembly_check.png"))
    print("静态核对图已保存")


if __name__ == "__main__":
    main()
