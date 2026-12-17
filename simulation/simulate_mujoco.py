# -*- coding: utf-8 -*-
"""
MuJoCo 控制闭环仿真：位置控制器驱动 5 关节沿抓取-抬放节拍运动，
渲染 MP4/GIF 与末端轨迹、关节角曲线。网格来自 SolidWorks 分组真实外形。
"""
import os
import numpy as np
import mujoco
import imageio.v2 as imageio
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
XML = os.path.join(HERE, "arm5dof.xml")

# 关节目标角节拍（弧度）：待机 -> 前伸 -> 下降抓取 -> 抬起 -> 移到放料侧 -> 下降放料
# 顺序 J1_yaw, J2_shoulder, J3_elbow, J4_wrist, J5_roll
WAYPOINTS = np.array([
    [0.00, 0.50, -0.60, 0.20, 0.00],   # 待机
    [0.00, 0.90, -1.10, 0.30, 0.00],   # 前伸
    [0.00, 1.10, -1.30, 0.40, 0.00],   # 下降
    [0.00, 0.70, -0.80, 0.20, 0.00],   # 抬起
    [0.70, 0.90, -1.10, 0.30, 0.00],   # 横移
    [0.70, 1.10, -1.30, 0.40, 0.00],   # 放料下降
    [0.70, 0.70, -0.80, 0.20, 0.00],   # 收回
    [0.00, 0.50, -0.60, 0.20, 0.00],   # 回待机
])
HOLD_STEPS = 60      # 每目标保持步数
BLEND_STEPS = 40     # 平滑过渡步数
DT = None


def build_target_sequence():
    """关节空间线性插值 + 过渡，返回每步目标角序列。"""
    seq = []
    for k in range(len(WAYPOINTS) - 1):
        a, b = WAYPOINTS[k], WAYPOINTS[k + 1]
        for _ in range(HOLD_STEPS):
            seq.append(a)
        for s in np.linspace(0, 1, BLEND_STEPS):
            seq.append(a + (b - a) * s)
    seq.append(WAYPOINTS[-1])
    return np.array(seq)


def main():
    model = mujoco.MjModel.from_xml_path(XML)
    data = mujoco.MjData(model)
    targets = build_target_sequence()
    n = len(targets)

    ee_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "end_effector")
    frames, ee_pos, joint_hist, ctrl_hist = [], [], [], []

    renderer = mujoco.Renderer(model, 480, 640)
    cam = mujoco.MjvCamera()
    cam.distance = 1.1
    cam.elevation = -12
    cam.azimuth = -70

    for i in range(n):
        data.ctrl[:] = targets[i]
        for _ in range(8):  # 每个控制步细分物理子步
            mujoco.mj_step(model, data)
        ee_pos.append(data.site_xpos[ee_id].copy())
        joint_hist.append(data.qpos[:].copy())
        ctrl_hist.append(targets[i].copy())

        if i % 6 == 0:
            renderer.update_scene(data, cam)
            frames.append(renderer.render())

    ee_pos = np.array(ee_pos)
    joint_hist = np.array(joint_hist)
    ctrl_hist = np.array(ctrl_hist)

    # 输出 GIF / MP4
    out_gif = os.path.join(HERE, "mujoco_simulation.gif")
    out_mp4 = os.path.join(HERE, "mujoco_simulation.mp4")
    imageio.mimsave(out_gif, frames, duration=0.06, loop=0)
    try:
        imageio.mimsave(out_mp4, frames, fps=15, quality=8)
        print("MP4:", out_mp4)
    except Exception as e:
        print("MP4 失败:", e)
    print("GIF:", out_gif, "帧数", len(frames))

    # 末端轨迹
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5), subplot_kw={"projection": "3d"})
    for a in ax:
        a.plot(ee_pos[:, 0], ee_pos[:, 1], ee_pos[:, 2], "-o", ms=3, color="#4f86c6")
        a.set_xlabel("x"); a.set_ylabel("y"); a.set_zlabel("z")
    ax[1].view_init(elev=89, azim=-75)
    fig.suptitle("MuJoCo 末端轨迹")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "mujoco_trajectory.png"), dpi=120)
    plt.close(fig)

    # 关节角跟踪曲线
    labels = ["J1 腰转", "J2 肩", "J3 肘", "J4 腕俯仰", "J5 滚转"]
    fig, ax = plt.subplots(figsize=(10, 5))
    for j in range(5):
        ax.plot(joint_hist[:, j], lw=1.5, label=f"{labels[j]} 实际")
        ax.plot(ctrl_hist[:, j], "--", lw=1, alpha=0.6, label=f"{labels[j]} 目标")
    ax.set_xlabel("步"); ax.set_ylabel("角度 rad"); ax.legend(ncol=2, fontsize=8)
    ax.set_title("关节位置闭环跟踪（实线实际 / 虚线目标）")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "mujoco_joints.png"), dpi=120)
    plt.close(fig)

    # 跟踪误差统计
    err = np.abs(joint_hist - ctrl_hist)
    print("最大关节跟踪误差 rad:", np.round(err.max(0), 4))
    print("末端起点/终点 mm:", np.round(ee_pos[0] * 1000, 1), np.round(ee_pos[-1] * 1000, 1))


if __name__ == "__main__":
    main()
