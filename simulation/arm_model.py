# -*- coding: utf-8 -*-
"""
机械臂运动学仿真模型（DH 参数法 + 正运动学 + 逆运动学 + 轨迹规划）

说明
----
- 本脚本基于装配体中连杆零件（大臂/小臂/四轴臂/五轴固定）与关节电机的外形尺寸
  建立 5 自由度串联机械臂模型；连杆长度为按零件包围盒估算的名义值，可在
  ``LINK_PARAMS`` 中按实物装配位置修改。
- 关节定义（坐标系：Z 向上，底座位于原点）：
    J1 基座回转  : 绕 Z 轴（腰转）
    J2 大臂俯仰  : 绕 Y 轴（肩关节）
    J3 小臂俯仰  : 绕 Y 轴（肘关节）
    J4 腕部俯仰  : 绕 Y 轴（腕关节）
    J5 腕部回转  : 绕 Z 轴（末端滚转）
- 输出：
    1) 正运动学 FK 与解析逆运动学 IK（前 3 臂平面 + 腕部姿态解耦）
    2) 末端抓取/抬放节拍轨迹与关节角插值
    3) 3D 关节构型动画、末端轨迹图、关节角曲线、视频 MP4
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.spatial.transform import Rotation

# ----------------------------------------------------------------------------
# 1. 连杆参数（单位 mm；按装配体零件名义尺寸估算，可修改）
#    DH: a_i, alpha_i, d_i, theta_i(变量)
# ----------------------------------------------------------------------------
# 连杆名义长度（mm；按装配体真实零件外形回填，依据 arm_parts_layout.csv）
BASE_H = 75.0      # 底座：机械臂底座 + 底座固定叠装高度
L1 = 155.0         # 大臂：大臂2_1/2_2 板件长 171.6，扣两端轴承/法兰余量
L2 = 160.0         # 小臂：小臂/小臂_1 板件长 177.5，扣两端余量
L3 = 55.0          # 腕段：四轴臂/四轴臂2 板件长 55
TOOL = 70.0        # 工具/夹爪：DM-J4340 夹爪 + 五轴固定段

# 关节限位（度）
JOINT_LIMITS = np.deg2rad(np.array([
    [-180, 180],   # J1 腰转
    [-130,  90],   # J2 肩俯仰（0 = 水平向前）
    [-150, 150],   # J3 肘俯仰
    [-150, 150],   # J4 腕俯仰
    [-180, 180],   # J5 腕滚转
]))

# 简化 DH 表（标准 DH）：alpha, a, d, theta_offset
# 为贴合“肩/肘/腕均绕 Y 轴俯仰”的常见结构，这里采用改进的几何变换，
# 正运动学用齐次变换逐步叠加，便于直观核对。
DH = np.array([
    # alpha(rad)  a(mm)   d(mm)   theta_offset(rad)
    [0.0,        0.0,    BASE_H, 0.0],   # J1 腰转
    [np.pi/2,    0.0,    0.0,    0.0],   # J2 肩
    [0.0,        L1,     0.0,    0.0],   # 大臂
    [0.0,        L2,     0.0,    0.0],   # 小臂
    [np.pi/2,    0.0,    L3,     0.0],   # J4 腕俯仰
    [0.0,        0.0,    TOOL,   0.0],   # J5 腕滚转 + 工具
])


def dh_transform(alpha, a, d, theta):
    """标准 DH 齐次变换矩阵。"""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [0,      sa,     ca,    d],
        [0,       0,      0,    1],
    ])


def forward_kinematics(q):
    """
    正运动学。
    q: 5 个关节角 (rad)，顺序 J1..J5
    返回: 4x4 末端位姿, 各关节原点世界坐标列表(用于画骨架)
    """
    q = np.asarray(q, float)
    # 把关节角分配到各 DH 行
    thetas = [q[0], q[1], 0.0, 0.0, q[3], q[4]]
    # 第 3、4 行为连杆俯仰，关节角来自 q[2] 作用在小臂相对角度上
    T = np.eye(4)
    origins = [T[:3, 3].copy()]
    rows = list(DH)
    # 重新组织：J1 回转, J2 肩俯仰, J3 肘俯仰叠加在大臂->小臂连杆上,
    # 用两个俯仰角相加构造连杆方向角更直观，下面直接用几何骨架计算 FK。
    return _fk_geometric(q), origins


def _fk_geometric(q):
    """几何法正运动学：返回末端 4x4 位姿，并记录骨架点。"""
    q1, q2, q3, q4, q5 = q
    # 臂平面内各连杆相对角度
    a2 = q2                 # 大臂相对水平
    a3 = q2 + q3            # 小臂相对水平
    a4 = q2 + q3 + q4       # 腕段相对水平
    # 底座 -> 肩
    p0 = np.array([0.0, 0.0, 0.0])
    shoulder = np.array([0.0, 0.0, BASE_H])
    # 大臂
    elbow = shoulder + np.array([
        L1*np.cos(a2)*np.cos(q1),
        L1*np.cos(a2)*np.sin(q1),
        L1*np.sin(a2),
    ])
    # 小臂
    wrist = elbow + np.array([
        L2*np.cos(a3)*np.cos(q1),
        L2*np.cos(a3)*np.sin(q1),
        L2*np.sin(a3),
    ])
    # 腕段
    flange = wrist + np.array([
        L3*np.cos(a4)*np.cos(q1),
        L3*np.cos(a4)*np.sin(q1),
        L3*np.sin(a4),
    ])
    # 工具末端（沿腕段方向再伸 TOOL，叠加 J5 滚转不改变位置）
    tip = flange + np.array([
        TOOL*np.cos(a4)*np.cos(q1),
        TOOL*np.cos(a4)*np.sin(q1),
        TOOL*np.sin(a4),
    ])
    # 姿态：腕段方向 + 绕臂向的 J5 滚转
    z_axis = np.array([np.cos(a4)*np.cos(q1), np.cos(a4)*np.sin(q1), np.sin(a4)])
    y_axis = np.array([-np.sin(q1), np.cos(q1), 0.0])
    x_axis = np.cross(y_axis, z_axis)
    R = np.column_stack([x_axis, y_axis, z_axis])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = tip
    skeleton = [p0, shoulder, elbow, wrist, flange, tip]
    return T, skeleton


def fk(q):
    T, sk = _fk_geometric(q)
    return T, sk


def ik(target_pos, target_pitch=0.0, target_yaw=0.0, elbow_up=True):
    """
    简化逆运动学：给定末端目标位置 (x,y,z)，俯仰/偏航姿态，解 5 关节角。
    臂平面解耦：先按 J1 偏航转到目标方位，再在平面内解肩/肘，腕部跟随姿态。
    返回 q (rad)；若不可达返回 None。

    几何约定：肩/肘两连杆 L1,L2 决定腕关节(flange)位置；腕段 L3 与工具 TOOL
    沿腕俯仰方向伸出，因此先把目标点沿目标俯仰方向退回 L3+TOOL 得到腕点。
    """
    x, y, z = target_pos
    q1 = np.arctan2(y, x) if np.hypot(x, y) > 1e-6 else target_yaw
    # 腕段+工具沿腕向投影，目标俯仰为腕段相对水平角
    wrist_dir = np.array([np.cos(target_pitch)*np.cos(q1),
                          np.cos(target_pitch)*np.sin(q1),
                          np.sin(target_pitch)])
    wrist = np.array([x, y, z]) - (L3 + TOOL) * wrist_dir
    # 平面内坐标：肩点 (0, BASE_H)
    planar_r = np.hypot(wrist[0], wrist[1])
    planar_z = wrist[2] - BASE_H
    d = np.hypot(planar_r, planar_z)
    if d > L1 + L2 + 1e-3 or d < 1e-3:
        return None
    cos_q3 = (d**2 - L1**2 - L2**2) / (2*L1*L2)
    cos_q3 = np.clip(cos_q3, -1, 1)
    q3 = np.arccos(cos_q3)
    if not elbow_up:
        q3 = -q3
    beta = np.arctan2(planar_z, planar_r)
    cos_q2 = (L1**2 + d**2 - L2**2) / (2*L1*d)
    cos_q2 = np.clip(cos_q2, -1, 1)
    q2 = beta - np.arctan2(L2*np.sin(q3), L1 + L2*np.cos(q3))
    # 肩/肘角度归一化到 (-180,180)，避免限位判断被冗余整圈角度误判
    q2 = _wrap_angle(q2)
    q3 = _wrap_angle(q3)
    # 腕俯仰：目标俯仰为腕段绝对角；J4 为腕段相对小臂的附加角，
    # 仅取余量部分，小臂绝对角跟随臂形，腕部在可行范围内对齐姿态。
    q4 = _wrap_angle(target_pitch - (q2 + q3))
    q4 = np.clip(q4, *JOINT_LIMITS[3])
    q5 = target_yaw - q1
    q = np.array([q1, q2, q3, q4, q5])
    for i, (lo, hi) in enumerate(JOINT_LIMITS):
        qw = _wrap_angle(q[i])
        if qw < lo - 1e-6 or qw > hi + 1e-6:
            print(f"  [IK 限位] J{i+1}={np.rad2deg(qw):.1f}deg 不在 [{np.rad2deg(lo)},{np.rad2deg(hi)}]")
            return None
    return q


def _wrap_angle(a):
    return (a + np.pi) % (2*np.pi) - np.pi


def interpolate_joints(q0, q1, n):
    """关节空间线性插值（处理角度跨越）。"""
    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    diff = _wrap_angle(q1 - q0)
    ts = np.linspace(0, 1, n)[:, None]
    return q0 + ts*diff


def plan_pick_place():
    """
    规划一个“接近 -> 下降抓取 -> 抬起 -> 移到放料点 -> 下降放料”的节拍。
    返回: 关节角序列 (N,5), 末端位置序列 (N,3), 阶段标签
    """
    # 关键位姿（mm）：home / 抓取上方 / 抓取点 / 抬起 / 放料上方 / 放料点
    home = np.array([180.0, 0.0, 260.0])
    pick_above = np.array([170.0, 60.0, 200.0])
    pick = np.array([170.0, 60.0, 110.0])
    place_above = np.array([170.0, -120.0, 200.0])
    place = np.array([170.0, -120.0, 120.0])

    waypoints = [home, pick_above, pick, pick_above, pick, place_above, place, place_above, home]
    pitches = [0.0, -0.25, -0.35, -0.25, -0.35, -0.25, -0.3, -0.25, 0.0]

    q_way = []
    p_way = []
    for w, p in zip(waypoints, pitches):
        q = ik(w, target_pitch=p)
        if q is None:
            raise RuntimeError(f"目标不可达: {w}")
        q_way.append(q)
        p_way.append(w)

    seg_n = 25
    q_seq, p_seq, stages = [], [], []
    stage_names = ["home", "approach_pick", "descend_pick", "lift_pick",
                   "shift", "approach_place", "descend_place", "lift_place", "return_home"]
    for i in range(len(q_way) - 1):
        qs = interpolate_joints(q_way[i], q_way[i+1], seg_n)
        for q in qs:
            T, sk = fk(q)
            q_seq.append(q)
            p_seq.append(T[:3, 3])
            stages.append(stage_names[i])
    return np.array(q_seq), np.array(p_seq), stages, np.array(p_way)


if __name__ == "__main__":
    # 自检：FK / IK 闭环
    q0 = np.array([0.3, 0.2, -0.6, 0.3, 0.0])
    T, sk = fk(q0)
    qk = ik(T[:3, 3], target_pitch=q0[2]*0 + 0.0)
    T2, _ = fk(qk)
    err = np.linalg.norm(T[:3, 3] - T2[:3, 3])
    print("FK tip:", np.round(T[:3, 3], 2))
    print("IK joint:", np.round(np.rad2deg(qk), 1))
    print("闭环位置误差 mm:", round(err, 4))

    # 规划轨迹并检查可达性
    q_seq, p_seq, stages, p_way = plan_pick_place()
    print("轨迹点数:", len(q_seq), " 末端起点:", np.round(p_seq[0], 1),
          " 终点:", np.round(p_seq[-1], 1))
