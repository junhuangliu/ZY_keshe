# -*- coding: utf-8 -*-
"""
真实外形网格动画仿真：
- 底座/底盘网格保持静止；
- 大臂、小臂、腕、夹爪四组真实网格按 FK 骨架做关节摆动；
- 每组网格先归一到“装配原点相对肩/肘/腕关节”的局部坐标，再随对应连杆坐标系变换。

说明：连杆分组网格来自 SolidWorks 真实零件外形；关节中心距与朝向以 arm_model 参数为准，
为几何运动学仿真（不含重力/惯性/碰撞）。
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import imageio.v2 as imageio

from arm_model import (fk, plan_pick_place, BASE_H, L1, L2, L3, TOOL)

HERE = os.path.dirname(os.path.abspath(__file__))
NPZ = os.path.join(HERE, "parts_mesh.npz")

COLORS = {"base": "#8a8f98", "upper_arm": "#4f86c6", "fore_arm": "#6fb387",
          "wrist": "#e0a94a", "gripper": "#c0504d", "other": "#c9c9c9"}

# 装配坐标系下各连杆的基准参考点（来自 SolidWorks 包围盒中心，单位 mm）
# 用于把真实网格归一到对应关节坐标系原点
REF = {
    "upper_arm": np.array([-1252.7, 359.0, -563.1]),
    "fore_arm":  np.array([-1296.1, 419.0, -524.6]),
    "wrist":     np.array([-1207.7, 453.8, -410.8]),
    "gripper":   np.array([-1223.3, 435.7, -455.8]),
}
BASE_REF = np.array([-1231.0, 312.0, -484.0])  # 装配系底座参考点(mm)


def load_groups():
    d = np.load(NPZ)
    out = {}
    for g in ["base", "upper_arm", "fore_arm", "wrist", "gripper", "other"]:
        v, t = d[f"{g}_v"], d[f"{g}_t"]
        out[g] = (v, t)
    return out


def link_poses(q):
    """返回各连杆在模型世界系下的 4x4 位姿（骨架关节点 + 连杆方向）。"""
    T, sk = fk(q)
    p0, shoulder, elbow, wrist, flange, tip = sk
    q1 = q[0]
    # 各连杆坐标系：原点 = 近端关节；z 轴 = 连杆伸出方向；y 轴 = 臂平面法向
    def frame(origin, direction):
        z = direction / (np.linalg.norm(direction) + 1e-9)
        y = np.array([-np.sin(q1), np.cos(q1), 0.0])
        y = y - z * np.dot(y, z)
        y = y / (np.linalg.norm(y) + 1e-9)
        x = np.cross(y, z)
        M = np.eye(4)
        M[:3, 0] = x
        M[:3, 1] = y
        M[:3, 2] = z
        M[:3, 3] = origin
        return M

    upper_dir = elbow - shoulder
    fore_dir = wrist - elbow
    wrist_dir = flange - wrist
    grip_dir = tip - flange
    return {
        "upper_arm": frame(shoulder, upper_dir),
        "fore_arm":  frame(elbow, fore_dir),
        "wrist":     frame(wrist, wrist_dir),
        "gripper":   frame(flange, grip_dir),
    }


def transform_mesh(v, M, ref):
    """把装配基准网格归一到局部，再按连杆位姿 M 变换。"""
    local = v - (ref - BASE_REF)
    R = M[:3, :3]
    t = M[:3, 3]
    return (R @ local.T).T + t


def render_frame(groups, poses, ax, stride=4, show_skeleton=True, skeleton=None):
    ax.clear()
    for g, (v, t) in groups.items():
        if len(v) == 0:
            continue
        if g in poses:
            vv = transform_mesh(v, poses[g], REF[g])
        else:
            vv = v
        ax.add_collection3d(Poly3DCollection(
            vv[t[::stride]], facecolor=COLORS[g], edgecolor="none", alpha=0.95))
    if show_skeleton and skeleton is not None:
        sk = np.array(skeleton)
        ax.plot(sk[:, 0], sk[:, 1], sk[:, 2], "k-", lw=1.2, alpha=0.6)
        ax.scatter(sk[:, 0], sk[:, 1], sk[:, 2], c="k", s=18)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=22, azim=-60)


def main():
    groups = load_groups()
    q_seq, p_seq, stages, p_way = plan_pick_place()
    print("动画帧数:", len(q_seq))

    # 装配系真实网格整体平移到模型系（模型系底座原点对应装配系底座参考点）
    base_ref = np.array([-1231.0, 312.0, -484.0])  # 装配系底座中心(mm)
    for g in groups:
        v, t = groups[g]
        groups[g] = (v - base_ref, t)

    span = BASE_H + L1 + L2 + L3 + TOOL
    lim = span * 0.65

    frames = []
    out_gif = os.path.join(HERE, "arm_simulation.gif")
    out_mp4 = os.path.join(HERE, "arm_simulation.mp4")

    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")

    n = len(q_seq)
    for i, q in enumerate(q_seq):
        poses = link_poses(q)
        _, sk = fk(q)
        render_frame(groups, poses, ax, stride=5, skeleton=sk)
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_zlim(0, span)
        ax.set_title(f"真实外形网格仿真  阶段:{stages[i]}  帧 {i+1}/{n}")
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())
        frames.append(buf.copy())
        if i % 20 == 0:
            print(f"  渲染 {i+1}/{n}")
    plt.close(fig)

    imageio.mimsave(out_gif, frames, duration=0.08, loop=0)
    try:
        imageio.mimsave(out_mp4, frames, fps=12, quality=8)
        print("MP4 已保存:", out_mp4)
    except Exception as e:
        print("MP4 导出失败:", e)
    print("GIF 已保存:", out_gif)


if __name__ == "__main__":
    main()
