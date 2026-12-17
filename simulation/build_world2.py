# -*- coding: utf-8 -*-
"""逐零件从 graph 的 3dxml 缓存读取几何，按各自 world 4x4 变换导出 STL，
再生成逐零件 body 的 MuJoCo 模型，保证每个组件独立定位、不被 build 合并吃掉偏移。"""
import os, json, numpy as np, trimesh, mujoco, scipy, re

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, 'sw_graph', 'CheLiang_v2', 'CheLiang')
OUT_STL = os.path.join(HERE, 'sw_graph', 'CheLiang_mjcf', 'mjcf', 'world_parts')
DST = os.path.join(HERE, 'sw_graph', 'CheLiang_mjcf', 'mjcf', 'CheLiang_world2.xml')
os.makedirs(OUT_STL, exist_ok=True)

def mat_to_pq(M):
    R = M[:3,:3]; t = M[:3,3]
    from scipy.spatial.transform import Rotation
    q = Rotation.from_matrix(R).as_quat()  # x y z w
    return t, [q[3], q[0], q[1], q[2]]      # mjcf w x y z

g = json.load(open(os.path.join(BASE, 'graph.json'), encoding='utf-8'))

def load_mesh(path):
    t = trimesh.load(path)
    if hasattr(t, 'to_geometry'):
        t = t.to_geometry()
    if isinstance(t, trimesh.Trimesh):
        return t
    # 多几何拼接
    geoms = list(t.geometry.values()) if hasattr(t, 'geometry') else [t]
    return trimesh.util.concatenate([x for x in geoms if isinstance(x, trimesh.Trimesh)])

# 导出每个组件的世界位姿 STL（把 world 变换 baked 进网格顶点，body 再放单位位姿）
parts = []
used_stl = []
for i, c in enumerate(g['components']):
    M = np.array(c['world']).reshape(4, 4)
    mp = os.path.join(BASE, c['mesh_file'])
    try:
        tm = load_mesh(mp)
    except Exception as e:
        print('skip', c['name'], repr(e)[:50]); continue
    if tm is None or len(tm.vertices) == 0:
        print('empty', c['name']); continue
    tm.apply_scale(0.001)  # 3DXML 细分是 mm，world 矩阵是米，先把几何缩到米
    # 把零件几何先归到局部原点（STL 顶点随 body 走），局部位姿由 body 的 world 矩阵负责
    tm.apply_translation(-tm.vertices.mean(0))
    # 超 200k 面的网格做简化，避免 MuJoCo STL 面数上限
    if len(tm.faces) > 190000:
        try:
            import fast_simplification
            res = fast_simplification.simplify(tm.vertices, tm.faces, target_count=150000)
            v2, f2 = res[0], res[1]
            tm = trimesh.Trimesh(vertices=v2, faces=f2, process=False)
            tm.apply_translation(-tm.vertices.mean(0))
        except Exception as e:
            print('simplify fail', c['name'][:20], repr(e)[:40])
    stl_name = f'part_{i}.stl'
    tm.export(os.path.join(OUT_STL, stl_name), file_type='stl')
    used_stl.append((c['name'], c['link_name'], stl_name))
    parts.append((c['name'], c['link_name'], M))

print('exported parts', len(parts))

# 生成 MJCF：每个零件 body 用单位位姿（世界位姿已 baked），稍后统一摆正/落地
mesh_xml = '\n  <asset>\n' + '\n'.join(
    f'    <mesh name="part_{i}" file="world_parts/{stl}"/>'
    for i, (_, _, stl) in enumerate(used_stl)
) + '\n  </asset>'

body_xml = []
for i, (name, link, M) in enumerate(parts):
    t, quat = mat_to_pq(M)
    body_xml.append(f'    <body name="part_{i}" pos="{" ".join(f"{x:.6f}" for x in t)}" '
        f'quat="{" ".join(f"{x:.6f}" for x in quat)}">\n'
        f'      <geom type="mesh" mesh="part_{i}" contype="0" conaffinity="0" rgba="0.65 0.65 0.7 1"/>\n'
        f'    </body>')

mjcf = f'''<mujoco model="CheLiang_world2">
  <compiler angle="radian" coordinate="local" inertiafromgeom="false"/>
  <option gravity="0 0 0"/>
{mesh_xml}
  <worldbody>
    <light name="light" pos="0 0 2" dir="0 0 -1"/>
    <geom name="floor" type="plane" size="3 3 0.05" rgba="0.9 0.9 0.9 1"/>
{chr(10).join(body_xml)}
  </worldbody>
</mujoco>'''
open(DST, 'w', encoding='utf-8').write(mjcf)

m = mujoco.MjModel.from_xml_path(DST); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
print('loaded nbody', m.nbody, 'nmesh', m.nmesh, 'ngeom', m.ngeom)

def bbox(mm, dd):
    xs=[];ys=[];zs=[]
    for b in range(mm.nbody):
        for gg in range(mm.body_geomadr[b], mm.body_geomadr[b]+mm.body_geomnum[b]):
            mid=int(mm.geom_dataid[gg])
            if mid<0: continue
            a=mm.mesh_vertadr[mid]; n=mm.mesh_vertnum[mid]; v=mm.mesh_vert[a:a+n]
            R=dd.xmat[b].reshape(3,3); vw=(R@v.T).T+dd.xpos[b]
            xs.append(vw[:,0]);ys.append(vw[:,1]);zs.append(vw[:,2])
    return np.concatenate(xs),np.concatenate(ys),np.concatenate(zs)
xs,ys,zs=bbox(m,d)
print('raw bbox x',round(xs.min(),3),round(xs.max(),3),'y',round(ys.min(),3),round(ys.max(),3),'z',round(zs.min(),3),round(zs.max(),3))
