# -*- coding: utf-8 -*-
"""
带真实零件网格的机械臂仿真渲染。
- 加载 arm_meshes.npz（从装配体 STEP 镶嵌的真实外形）
- 按 arm_model 的关节构型，把各连杆网格变换到对应关节坐标系
- 输出 3D 实体动画 MP4/GIF + 轨迹图 + 关节角图
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from arm_model import (fk, plan_pick_place, JOINT_LIMITS, BASE_H, L1, L2, L3, TOOL)

HERE = os.path.dirname(os.path.abspath(__file__))
MESH = os.path.join(HERE, "arm_meshes.npz")

# 各连杆配色
COLORS = {
    "base": "#9aa5b1",
    "upper_arm": "#1f6fb2",
    "fore_arm": "#3fa7d6",
    "wrist": "#e8a13b",
    "gripper": "#e8743b",
}


def load_meshes():
    d = np.load(MESH)
    meshes = {}
    for g in COLORS:
        meshes[g] = (d[f"{g}_v"], d[f"{g}_t"])
    # 装配体原始参考变换（米 -> mm），用于静态对齐检查
    ref_T = {}
    for g in COLORS:
        if f"{g}_T" in d:
            ref_T[g] = d[f"{g}_T"]
    return meshes, ref_T


def link_poses(q):
    """
    计算 5 个连杆在世界坐标系下的 4x4 齐次变换。
    连杆顺序: base / upper_arm / fore_arm / wrist / gripper
    关节角 q: J1 腰转, J2 肩, J3 肘, J4 腕俯仰, J5 腕滚转
    """
    q1, q2, q3, q4, q5 = q
    # 底座：仅腰转，原点在地面
    T_base = np.eye(4)
    T_base[:3, :3] = rot_z(q1)
    T_base[2, 3] = 0

    # 肩关节位置（底座坐标系）
    shoulder = np.array([0, 0, BASE_H])
    # 大臂：肩俯仰 q2
    T_upper = np.eye(4)
    T_upper[:3, :3] = rot_z(q1) @ rot_y(q2)
    T_upper[:3, 3] = shoulder

    # 肘关节位置（世界系）
    elbow = shoulder + np.array([
        L1*np.cos(q2)*np.cos(q1), L1*np.cos(q2)*np.sin(q1), L1*np.sin(q2)])
    # 小臂：绝对角 q2+q3
    a3 = q2 + q3
    T_fore = np.eye(4)
    T_fore[:3, :3] = rot_z(q1) @ rot_y(a3)
    T_fore[:3, 3] = elbow

    # 腕关节位置
    wrist = elbow + np.array([
        L2*np.cos(a3)*np.cos(q1), L2*np.cos(a3)*np.sin(q1), L2*np.sin(a3)])
    # 腕段：绝对角 q2+q3+q4
    a4 = q2 + q3 + q4
    T_wrist = np.eye(4)
    T_wrist[:3, :3] = rot_z(q1) @ rot_y(a4)
    T_wrist[:3, 3] = wrist

    # 夹爪：腕段方向 + J5 滚转
    T_grip = np.eye(4)
    Rz = rot_z(q1)
    Ry = rot_y(a4)
    Rroll = rot_axis(Rz @ np.array([0, 0, 1]), q5)
    T_grip[:3, :3] = Rz @ Ry @ Rroll
    T_grip[:3, 3] = wrist + np.array([
        L3*np.cos(a4)*np.cos(q1), L3*np.cos(a4)*np.sin(q1), L3*np.sin(a4)])

    return {"base": T_base, "upper_arm": T_upper, "fore_arm": T_fore,
            "wrist": T_wrist, "gripper": T_grip}


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_axis(axis, a):
    axis = axis / (np.linalg.norm(axis) + 1e-9)
    c, s = np.cos(a), np.sin(a)
    x, y, z = axis
    C = 1 - c
    return np.array([
        [c+x*x*C, x*y*C-z*s, x*z*C+y*s],
        [y*x*C+z*s, c+y*y*C, y*z*C-x*s],
        [z*x*C-y*s, z*y*C+x*s, c+z*z*C]])


def transform_mesh(v, T):
    vh = np.hstack([v, np.ones((len(v), 1))])
    return (T @ vh.T).T[:, :3]


def add_mesh(ax, v, t, T, color, alpha=0.95):
    vt = transform_mesh(v, T)
    tris = vt[t]
    pc = Poly3DCollection(tris, facecolor=color, edgecolor="none",
                          alpha=alpha, linewidths=0)
    ax.add_collection3d(pc)


def render(q_seq, p_seq, stages, meshes, fps=24):
    import imageio.v2 as imageio
    n = len(q_seq)
    frames = []
    lim = 300

    for i in range(n):
        poses = link_poses(q_seq[i])
        fig = plt.figure(figsize=(11, 8))
        ax = fig.add_subplot(111, projection="3d")
        for g, (v, t) in meshes.items():
            add_mesh(ax, v, t, poses[g], COLORS[g])
        # 末端轨迹淡色
        ax.plot(p_seq[:i+1, 0], p_seq[:i+1, 1], p_seq[:i+1, 2],
                "-", color="#777", lw=1, alpha=0.5)
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(0, 300)
        ax.view_init(elev=26, azim=-58)
        ax.set_title(f"机械臂实物外形仿真  帧 {i+1}/{n}  {stages[i]}")
        ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)"); ax.set_zlabel("Z (mm)")
        ax.set_box_aspect((1, 1, 1))
        fig.canvas.draw()
        buf = np.frombuffer(fig.canvas.buffer_rgba(), dtype=np.uint8)
        buf = buf.reshape(fig.canvas.get_width_height()[::-1] + (4,))
        frames.append(buf[..., :3])
        plt.close(fig)
        if i % 40 == 0:
            print(f"  渲染 {i+1}/{n}")

    mp4 = os.path.join(HERE, "arm_simulation.mp4")
    imageio.mimsave(mp4, frames, fps=fps, quality=8)
    print("MP4:", mp4)
    gif = os.path.join(HERE, "arm_simulation.gif")
    imageio.mimsave(gif, frames[::2], duration=1/12)
    print("GIF:", gif)


def plot_joints(q_seq):
    labels = ["J1 腰转", "J2 肩俯仰", "J3 肘俯仰", "J4 腕俯仰", "J5 腕滚转"]
    fig, axes = plt.subplots(5, 1, figsize=(11, 9), sharex=True)
    t = np.arange(len(q_seq))
    for k, ax in enumerate(axes):
        ax.plot(t, np.rad2deg(q_seq[:, k]), color="#1f6fb2")
        lo, hi = np.rad2deg(JOINT_LIMITS[k])
        ax.axhline(lo, color="r", ls="--", lw=0.8)
        ax.axhline(hi, color="r", ls="--", lw=0.8)
        ax.set_ylabel(labels[k]); ax.grid(alpha=0.3)
    axes[-1].set_xlabel("轨迹帧")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "joint_angles.png"), dpi=130)
    plt.close(fig)


def render_assembly(ref_T, meshes, out_png):
    """按装配体原始变换渲染一帧，检查网格朝向/位置是否与实物一致。"""
    fig = plt.figure(figsize=(11, 8))
    ax = fig.add_subplot(111, projection="3d")
    for g, (v, t) in meshes.items():
        if g in ref_T:
            T = ref_T[g].copy()
            T[:3, 3] *= 1000
            add_mesh(ax, v, t, T, COLORS[g])
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=26, azim=-58)
    ax.set_title("装配体原始姿态核对")
    fig.savefig(out_png, dpi=120)
    plt.close(fig)


def main():
    meshes, ref_T = load_meshes()
    render_assembly(ref_T, meshes, os.path.join(HERE, "assembly_check.png"))
    q_seq, p_seq, stages, p_way = plan_pick_place()
    render(q_seq, p_seq, stages, meshes)
    plot_joints(q_seq)
    np.save(os.path.join(HERE, "joint_sequence.npy"), q_seq)
    np.save(os.path.join(HERE, "end_positions.npy"), p_seq)


if __name__ == "__main__":
    main()
