# -*- coding: utf-8 -*-
"""把 v4 无 config build 出的 MuJoCo 模型处理成静态摆正、贴地、归中版本。

- 去掉全部 joint / actuator / keyframe（纯静态预览，不接物理，避免抽搐）
- 复用早先认可版的摆正四元数（Y-up -> Z-up，整车放平）
- 按网格真实 bbox 平移：z 落 0、xy 归中
"""
import os, re, numpy as np, mujoco, glob

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = glob.glob(os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                             'mjcf', '*.xml'))[0]
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_v4', 'CheLiang_copy_mjcf',
                   'mjcf', 'CheLiang_copy_settle.xml')

s = open(SRC, encoding='utf-8').read()

# 1) 去关节 / 执行器 / keyframe（静态预览）
s = re.sub(r'\s*<joint[^>]*/>', '', s)
s = re.sub(r'\s*<position[^>]*/>', '', s)
s = re.sub(r'\s*<general[^>]*/>', '', s)
s = re.sub(r'\s*<actuator>\s*</actuator>', '', s)
s = re.sub(r'\s*<keyframe>.*?</keyframe>', '', s, flags=re.S)

# 2) 套认可版摆正姿态（包一层 root_fix）
FIX_QUAT = "0.65180 0.74566 0.13837 0.00000"
if '<body name="root_fix"' not in s:
    s = s.replace('<body name="base_link" pos="0 0 0">',
                  f'<body name="root_fix" pos="0 0 0" quat="{FIX_QUAT}">\n        <body name="base_link" pos="0 0 0">', 1)
    s = s.replace('</body>\n  </worldbody>', '</body>\n      </body>\n  </worldbody>', 1)

open(DST, 'w', encoding='utf-8').write(s)

m = mujoco.MjModel.from_xml_path(DST)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)


def bbox(mm, dd):
    xs, ys, zs = [], [], []
    for b in range(mm.nbody):
        for g in range(mm.body_geomadr[b], mm.body_geomadr[b] + mm.body_geomnum[b]):
            mid = mm.geom_dataid[g]
            if mid < 0:
                continue
            a = mm.mesh_vertadr[mid]; n = mm.mesh_vertnum[mid]
            v = mm.mesh_vert[a:a+n]; R = dd.xmat[b].reshape(3, 3)
            vw = (R @ v.T).T + dd.xpos[b]
            xs.append(vw[:, 0]); ys.append(vw[:, 1]); zs.append(vw[:, 2])
    return np.concatenate(xs), np.concatenate(ys), np.concatenate(zs)


xs, ys, zs = bbox(m, d)
print('posed bbox x', round(xs.min(), 3), round(xs.max(), 3),
      'y', round(ys.min(), 3), round(ys.max(), 3),
      'z', round(zs.min(), 3), round(zs.max(), 3))

shift = np.array([-(xs.min() + xs.max()) / 2, -(ys.min() + ys.max()) / 2, -zs.min()])
print('shift', np.round(shift, 3))
newpos = ' '.join(f'{x:.6f}' for x in shift)
s = s.replace('<body name="root_fix" pos="0 0 0" quat="' + FIX_QUAT + '"',
              f'<body name="root_fix" pos="{newpos}" quat="{FIX_QUAT}"')
open(DST, 'w', encoding='utf-8').write(s)

m2 = mujoco.MjModel.from_xml_path(DST); d2 = mujoco.MjData(m2)
mujoco.mj_forward(m2, d2)
xs, ys, zs = bbox(m2, d2)
print('FINAL nbody', m2.nbody, 'nmesh', m2.nmesh, 'njnt', m2.njnt,
      'z', round(zs.min(), 3), round(zs.max(), 3))
print('DST', DST)
