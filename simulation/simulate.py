# -*- coding: utf-8 -*-
"""
机械臂仿真可视化：
- 3D 骨架动画（关节连杆 + 末端夹持器）
- 末端轨迹（3D 空间曲线 + 俯视图/侧视图）
- 各关节角随时间曲线
- 导出 MP4 动画与 PNG 图表
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import imageio.v2 as imageio
import imageio_ffmpeg

# 让 matplotlib 找到 imageio-ffmpeg 自带的 ffmpeg
os.environ["IMAGEIO_FFMPEG_EXE"] = imageio_ffmpeg.get_ffmpeg_exe()
plt.rcParams["animation.ffmpeg_path"] = imageio_ffmpeg.get_ffmpeg_exe()

from arm_model import (fk, plan_pick_place, JOINT_LIMITS, BASE_H, L1, L2, L3,
                       TOOL, np)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

OUT = os.path.dirname(os.path.abspath(__file__))


def skeleton_points(q):
    _, sk = fk(q)
    return np.array(sk)


def render_frames(q_seq, p_seq, stages, fps=30):
    n = len(q_seq)
    frames = []
    lim = 320
    for i in range(n):
        figf = plt.figure(figsize=(10, 7))
        axf = figf.add_subplot(111, projection="3d")
        axf.plot(p_seq[:, 0], p_seq[:, 1], p_seq[:, 2], "-",
                 color="#9bb7d4", lw=1.2, alpha=0.6)
        th = np.linspace(0, 2*np.pi, 40)
        axf.plot(40*np.cos(th), 40*np.sin(th), np.zeros_like(th), color="#888", lw=2)
        sk = skeleton_points(q_seq[i])
        axf.plot(sk[:, 0], sk[:, 1], sk[:, 2], "-o", color="#1f6fb2",
                 lw=3, markersize=7, markerfacecolor="#e8743b")
        axf.set_xlim(-lim, lim); axf.set_ylim(-lim, lim); axf.set_zlim(0, 320)
        axf.view_init(elev=28, azim=-60)
        axf.set_title(f"帧 {i+1}/{n}  阶段: {stages[i]}")
        axf.set_xlabel("X (mm)"); axf.set_ylabel("Y (mm)"); axf.set_zlabel("Z (mm)")
        figf.canvas.draw()
        buf = np.frombuffer(figf.canvas.buffer_rgba(), dtype=np.uint8)
        buf = buf.reshape(figf.canvas.get_width_height()[::-1] + (4,))
        frames.append(buf[..., :3])
        plt.close(figf)

    mp4 = os.path.join(OUT, "arm_simulation.mp4")
    imageio.mimsave(mp4, frames, fps=fps, quality=8)
    print("MP4:", mp4)

    gif = os.path.join(OUT, "arm_simulation.gif")
    imageio.mimsave(gif, frames[::2], duration=1/12)
    print("GIF:", gif)


def plot_trajectory(p_seq, p_way):
    fig = plt.figure(figsize=(15, 4.5))
    ax1 = fig.add_subplot(131, projection="3d")
    ax1.plot(p_seq[:, 0], p_seq[:, 1], p_seq[:, 2], "-", color="#1f6fb2")
    ax1.scatter(p_way[:, 0], p_way[:, 1], p_way[:, 2], color="red", s=40)
    ax1.set_title("末端 3D 轨迹"); ax1.set_xlabel("X"); ax1.set_ylabel("Y"); ax1.set_zlabel("Z")

    ax2 = fig.add_subplot(132)
    ax2.plot(p_seq[:, 0], p_seq[:, 1], "-", color="#1f6fb2")
    ax2.scatter(p_way[:, 0], p_way[:, 1], color="red")
    ax2.set_title("俯视 XY 轨迹"); ax2.set_xlabel("X (mm)"); ax2.set_ylabel("Y (mm)"); ax2.axis("equal")

    ax3 = fig.add_subplot(133)
    ax3.plot(p_seq[:, 0], p_seq[:, 2], "-", color="#e8743b")
    ax3.scatter(p_way[:, 0], p_way[:, 2], color="red")
    ax3.set_title("侧视 XZ 轨迹"); ax3.set_xlabel("X (mm)"); ax3.set_ylabel("Z (mm)")
    fig.tight_layout()
    out = os.path.join(OUT, "end_effector_trajectory.png")
    fig.savefig(out, dpi=130)
    print("轨迹图:", out)
    plt.close(fig)


def plot_joints(q_seq):
    labels = ["J1 腰转", "J2 肩俯仰", "J3 肘俯仰", "J4 腕俯仰", "J5 腕滚转"]
    fig, axes = plt.subplots(5, 1, figsize=(11, 9), sharex=True)
    t = np.arange(len(q_seq))
    for k, ax in enumerate(axes):
        ax.plot(t, np.rad2deg(q_seq[:, k]), color="#1f6fb2")
        lo, hi = np.rad2deg(JOINT_LIMITS[k])
        ax.axhline(lo, color="r", ls="--", lw=0.8); ax.axhline(hi, color="r", ls="--", lw=0.8)
        ax.set_ylabel(labels[k]); ax.grid(alpha=0.3)
    axes[-1].set_xlabel("轨迹帧")
    fig.tight_layout()
    out = os.path.join(OUT, "joint_angles.png")
    fig.savefig(out, dpi=130)
    print("关节角图:", out)
    plt.close(fig)


def main():
    q_seq, p_seq, stages, p_way = plan_pick_place()
    np.save(os.path.join(OUT, "joint_sequence.npy"), q_seq)
    np.save(os.path.join(OUT, "end_positions.npy"), p_seq)
    render_frames(q_seq, p_seq, stages)
    plot_trajectory(p_seq, p_way)
    plot_joints(q_seq)
    # 可达性统计
    print(f"末端位置: 最小 {p_seq.min(axis=0).round(1)}  最大 {p_seq.max(axis=0).round(1)}")


if __name__ == "__main__":
    main()
