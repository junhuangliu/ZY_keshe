# -*- coding: utf-8 -*-
"""按 graph.json 每个组件的 world 4x4 变换逐零件挂 body 重建 MuJoCo 静态模型。
不再用 build 的合并 body，避免固定子装配被合并吃掉零件局部偏移。"""
import os, re, json, numpy as np, mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, 'sw_graph', 'CheLiang_v2', 'CheLiang')
MJCF_DIR = os.path.join(HERE, 'sw_graph', 'CheLiang_v2', 'CheLiang_mjcf', 'mjcf')
BUILD_XML = os.path.join(MJCF_DIR, 'CheLiang.xml')
ASSETS = os.path.join(MJCF_DIR, 'assets')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_mjcf', 'mjcf', 'CheLiang_world.xml')

g = json.load(open(os.path.join(BASE, 'graph.json'), encoding='utf-8'))
xml = open(BUILD_XML, encoding='utf-8').read()

# build body -> mesh names 与 geom 局部 pos/quat（在 build 坐标系里）
body_mesh = {}   # body -> list[(mesh_name, geom_local_pos, geom_local_quat, rgba)]
body_blocks = re.findall(r'<body name="([^"]+)"[^>]*>(.*?)</body>', xml, re.S)
for bname, block in body_blocks:
    items = []
    for gm in re.finditer(r'<geom\b[^>]*mesh="([^"]+)"[^>]*/?>', block):
        gtag = gm.group(0)
        mesh = gm.group(1)
        pm = re.search(r'pos="([^"]+)"', gtag)
        pos = [float(x) for x in pm.group(1).split()] if pm else [0,0,0]
        qm = re.search(r'quat="([^"]+)"', gtag)
        quat = [float(x) for x in qm.group(1).split()] if qm else [1,0,0,0]
        rm = re.search(r'rgba="([^"]+)"', gtag)
        rgba = rm.group(1) if rm else '0.7 0.7 0.75 1'
        items.append((mesh, pos, quat, rgba))
    body_mesh[bname] = items

# graph component -> link_name -> build body 上的 mesh 项
def comp_meshes(link):
    return body_mesh.get(link, [])

# 提取 build 里的 mesh 定义（name -> file）供复用
mesh_file = dict(re.findall(r'<mesh name="([^"]+)" file="([^"]+)"', xml))

def mat_to_pq(M):
    R = M[:3,:3]; t = M[:3,3]
    # 正交化 R 并转 quat
    from scipy.spatial.transform import Rotation
    q = Rotation.from_matrix(R).as_quat()  # x y z w
    return t, [q[3], q[0], q[1], q[2]]  # mjcf w x y z

# 收集所有出现的 mesh 引用，写 mesh 段
used = {}
bodies_xml = []
for i, c in enumerate(g['components']):
    M = np.array(c['world']).reshape(4,4)
    t, quat = mat_to_pq(M)
    items = comp_meshes(c['link_name'])
    if not items:
        continue
    safe = re.sub(r'[^A-Za-z0-9_]', '_', c['link_name'])
    body_name = f'part_{i}_{safe}'
    geom_tags = []
    for mesh, lpos, lquat, rgba in items:
        used[mesh] = mesh_file[mesh]
        geom_tags.append(
            f'      <geom type="mesh" mesh="{mesh}" pos="{" ".join(f"{x:.6f}" for x in lpos)}" '
            f'quat="{" ".join(f"{x:.6f}" for x in lquat)}" '
            f'contype="0" conaffinity="0" rgba="{rgba}"/>'
        )
    bodies_xml.append(
        f'    <body name="{body_name}" pos="{" ".join(f"{x:.6f}" for x in t)}" '
        f'quat="{" ".join(f"{x:.6f}" for x in quat)}">\n' + '\n'.join(geom_tags) + '\n    </body>'
    )

mesh_xml = '\n  <asset>\n' + '\n'.join(
    f'    <mesh name="{n}" file="assets/{f}"/>' for n, f in sorted(used.items())
) + '\n  </asset>'

mjcf = f'''<mujoco model="CheLiang_world">
  <compiler angle="radian" coordinate="local" inertiafromgeom="false"/>
  <option gravity="0 0 0"/>
{mesh_xml}
  <worldbody>
    <light name="light" pos="0 0 2" dir="0 0 -1"/>
    <geom name="floor" type="plane" size="3 3 0.05" rgba="0.9 0.9 0.9 1"/>
{chr(10).join(bodies_xml)}
  </worldbody>
</mujoco>'''

os.makedirs(os.path.dirname(DST), exist_ok=True)
open(DST, 'w', encoding='utf-8').write(mjcf)

m = mujoco.MjModel.from_xml_path(DST); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
print('built bodies', m.nbody, 'meshes', m.nmesh)

# 真实世界 bbox（build 坐标系），落地归中
xs=[];ys=[];zs=[]
for b in range(m.nbody):
    for gg in range(m.body_geomadr[b], m.body_geomadr[b]+m.body_geomnum[b]):
        mid=int(m.geom_dataid[gg])
        if mid<0: continue
        a=m.mesh_vertadr[mid]; n=m.mesh_vertnum[mid]; v=m.mesh_vert[a:a+n]
        R=d.xmat[b].reshape(3,3); vw=(R@v.T).T+d.xpos[b]
        xs.append(vw[:,0]);ys.append(vw[:,1]);zs.append(vw[:,2])
xs=np.concatenate(xs);ys=np.concatenate(ys);zs=np.concatenate(zs)
print('raw bbox z', round(zs.min(),3), round(zs.max(),3), 'x', round(xs.min(),3), round(xs.max(),3), 'y', round(ys.min(),3), round(ys.max(),3))
