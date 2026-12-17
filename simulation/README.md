# 机械臂运动学仿真说明

## 一、仿真结果（本目录 `simulation/`）

| 文件 | 内容 |
|---|---|
| `arm_simulation.mp4` | 3D 机械臂抓取—抬放节拍动画（200 帧，30 fps） |
| `arm_simulation.gif` | 同内容 GIF 动图，便于直接预览 |
| `end_effector_trajectory.png` | 末端执行器 3D / 俯视 / 侧视轨迹 |
| `joint_angles.png` | 5 个关节角随时间变化曲线（红色虚线为关节限位） |
| `joint_sequence.npy` | 整条轨迹的关节角序列（rad，形状 200×5） |
| `end_positions.npy` | 对应末端位置序列（mm，形状 200×3） |
| `arm_model.py` | 运动学模型：正运动学 FK、解析逆运动学 IK、轨迹规划 |
| `simulate.py` | 可视化与动画/图表导出脚本 |
| `inspect_step.py` | 读取 STEP 零件包围盒、估算连杆尺寸的工具脚本 |

## 二、模型结构（5 自由度串联臂）

坐标系：底座在原点，Z 轴向上，单位 mm。

| 关节 | 名称 | 运动 |
|---|---|---|
| J1 | 腰转 | 绕 Z 轴回转 |
| J2 | 肩俯仰 | 绕 Y 轴俯仰 |
| J3 | 肘俯仰 | 绕 Y 轴俯仰 |
| J4 | 腕俯仰 | 绕 Y 轴俯仰 |
| J5 | 腕滚转 | 绕臂向回转 |

连杆参数已从真实装配体零件外形回填（`arm_parts_layout.csv`）：

| 参数 | 值(mm) | 实物依据 |
|---|---|---|
| 底座高度 `BASE_H` | 75 | 机械臂底座(95×8) + 底座固定(80×37.5×33.5) 叠装 |
| 大臂 `L1` | 155 | 大臂2_1/2_2 板件长 171.6，扣两端轴承/法兰余量 |
| 小臂 `L2` | 160 | 小臂/小臂_1 板件长 177.5，扣两端余量 |
| 腕段 `L3` | 55 | 四轴臂/四轴臂2 板件长 55 |
| 工具 `TOOL` | 70 | DM-J4340 夹爪 + 五轴固定段 |

> 注：板件外形长度 ≠ 关节中心距；L1/L2 为扣除两端安装余量后的估计中心距。
> 如需精确值，在 SolidWorks 中量取相邻关节轴孔中心距后回填 `arm_model.py`。

仿真节拍：回零位 → 接近抓取点 → 下降抓取 → 抬起 → 移到放料点 → 下降放料 → 抬起 → 回零。

## 三、如何重新运行

本机 Python：`C:\Users\JunHuangliu\AppData\Local\Python\pythoncore-3.14-64\python.exe`

```powershell
cd D:\ProgramData\git_program\ZY_keshe\simulation
& "C:\Users\JunHuangliu\AppData\Local\Python\pythoncore-3.14-64\python.exe" simulate.py
```

依赖：`numpy scipy matplotlib imageio imageio-ffmpeg`（已安装）。

## 四、修改方式

1. **改连杆长度**：编辑 `arm_model.py` 顶部的 `BASE_H / L1 / L2 / L3 / TOOL`。
2. **改目标点位姿**：编辑 `plan_pick_place()` 中的 `waypoints`（mm）与 `pitches`（rad）。
3. **改关节限位**：编辑 `JOINT_LIMITS`（度）。
4. **读自己的轨迹数据**：直接加载 `joint_sequence.npy` / `end_positions.npy`。

## 五、已知限制（重要）

- 连杆长度取自零件**外形包围盒**并扣除安装余量估计，未直接读取配合中的关节轴孔中心；
  精确关节中心距应在 SolidWorks 中测量轴孔间距后回填 `L1/L2/L3`。
- 装配体中底盘麦轮、底盘梁、电机 PCB 等底座件已剔除；提取脚本 `extract_arm_layout.py`
  可重新从装配体导出 `arm_parts_layout.csv`。
- 这是**运动学仿真**（几何位置/姿态），未包含重力、惯性、电机扭矩、碰撞干涉等动力学内容；
  若需要受力/电机选型级仿真，应在 SolidWorks Simulation 或导入 URDF/MuJoCo 中做动力学仿真。
- 逆运动学为平面臂解耦的解析解，腕部姿态在限位内做了截断；复杂姿态目标可能需要数值 IK。
