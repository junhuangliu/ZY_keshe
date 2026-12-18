# v5 机械臂移动底盘 MuJoCo 仿真

## 文件
- `CheLiang_v5_settle.xml` — 当前可动模型（摆正贴地、5 个位置伺服）。
- `CheLiang_v5.xml` — build 原始输出（未套摆正位姿）。
- `CheLiang_v5.joints.yaml` — 运动链配置：底盘固定，转盘回转，大臂/小臂/四轴/五轴依次铰接；末端电机（ZDT_X28）随五轴固定，不单独转动。
- `assets/` — 真实零件 STL 网格。

## 启动查看器
用带依赖的 Python 运行：
```
"C:\Users\JunHuangliu\AppData\Local\Python\pythoncore-3.14-64\python.exe" view_v5_arm.py
```
或双击 `启动仿真.bat`。弹出 MuJoCo 窗口后，左侧面板 **Actuators** 组里有 5 个滑块，对应：
1. `DiPan...JiXieBiDiZuo` — J1 转盘回转
2. `JiXieBiDiZuo...DaBi`   — J2 大臂俯仰
3. `DaBi...XiaoBi`         — J3 小臂俯仰
4. `XiaoBi...SiZhouGuDing_3` — J4 四轴/桡转（转子：四轴固定-3）
5. `SiZhouGuDing_3...WuZhouGuDing_1` — J5 五轴/腕摆（转子：五轴固定-1）
按 `R` 全部回零；鼠标左键旋转视角、右键平移、滚轮缩放。

## 已核对
- 8 body / 5 hinge / 5 伺服，加载无报错；静止贴地，qpos/qvel 无 NaN。
- J4/J5 活动件归属：J4 转子为四轴固定-3（含四轴电机 DM-J4340、电机固定 1/2、四轴臂-2、四轴臂2-1）；J5 转子为五轴固定-1（含 ZDT_X35 电机-9、法兰 d5、法兰 d4、轴承 gb-5）；末端 ZDT_X28 固定在五轴固定-1 上。
- 铰接轴取自装配体同心配合：J4/J5 均为桡关节输出轴 `[0.783,-0.447,-0.433]` 系。

## 待标定参数（占位值，后续按实物填）
- 连杆质量/惯量：目前沿用 SW 抽取值，未标定。
- 伺服：`kp=50, kv=1`，`forcerange=-10 10`，关节限位 `±π`，均为占位。
- 底盘为固定基座，麦轮未做地面滚动驱动；轮轴对齐暂未调整（按之前要求搁置）。

## 改装配体后重建
1. 重新抽取 graph（sw2robot extract）；
2. 改 `CheLiang_v5.joints.yaml` 的 parent/child/axis_dir/axis_point；
3. 运行 `build_v5.py`，再运行 `make_v5_settle.py` 套摆正位姿；
4. 启动 `view_v5_arm.py` 查看。

