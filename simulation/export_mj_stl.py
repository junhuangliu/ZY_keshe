# -*- coding: utf-8 -*-
"""
把 parts_mesh.npz 的分组网格按装配参考点归一到各自连杆坐标系，导出 MuJoCo 可用 STL。
坐标系约定（MuJoCo 模型系，米）：
  底座原点 O 取装配系底座中心；模型系 Z 向上，臂在 XZ 平面摆动。
  连杆局部网格 = 装配顶点 - 该连杆参考中心；父关节原点 = 参考中心在模型系中的位置。
"""
import os
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
NPZ = os.path.join(HERE, "parts_mesh.npz")
OUT = os.path.join(HERE, "mj_mesh")
os.makedirs(OUT, exist_ok=True)

# 装配系参考中心（mm，来自 SolidWorks 包围盒中心），base 为模型系原点
REF_MM = {
    "base":      np.array([-1233.0, 327.0, -486.0]),
    "upper_arm": np.array([-1231.0, 366.0, -566.0]),
    "fore_arm":  np.array([-1304.0, 413.0, -510.0]),
    "wrist":     np.array([-1180.0, 432.0, -438.0]),
    "gripper":   np.array([-1239.0, 434.0, -482.0]),
    "other":     np.array([-1271.0, 392.0, -495.0]),
}
# 装配系 Z 向下为负，模型系 Z 向上：装配 z -> 模型 z 用 -(z - O_z)；X/Y 平移
def to_model(pts_mm, ref):
    O = REF_MM["base"]
    x = (pts_mm[:, 0] - O[0]) / 1000.0
    y = (pts_mm[:, 1] - O[1]) / 1000.0
    z = -(pts_mm[:, 2] - O[2]) / 1000.0
    return np.column_stack([x, y, z])


def main():
    d = np.load(NPZ)
    refs = {}
    for g in ["base", "upper_arm", "fore_arm", "wrist", "gripper", "other"]:
        v, t = d[f"{g}_v"], d[f"{g}_t"]
        if len(v) == 0:
            continue
        vm = to_model(v, REF_MM[g])
        # 连杆局部坐标：减去包围盒中心在模型系中的位置（盒中心，非质心），避免偏置
        box_center = (vm.min(0) + vm.max(0)) / 2.0
        local = vm - box_center
        # 保持 MuJoCo 模型系 (x, y, z-up) 坐标，不再做轴交换；STL 顶点直接按模型系写入
        # 源网格体积为负（法线朝内），翻转面序使法线朝外
        t = t[:, [0, 2, 1]]
        mesh = trimesh.Trimesh(vertices=local, faces=t, process=False)
        mesh.export(os.path.join(OUT, f"{g}.stl"))
        refs[g] = box_center
        print(f"{g:<11} 局部中心 {np.round(local.mean(0),3)} 模型盒中心 {np.round(box_center,3)}")
    np.savez(os.path.join(HERE, "mj_refs.npz"), **refs)


if __name__ == "__main__":
    main()
