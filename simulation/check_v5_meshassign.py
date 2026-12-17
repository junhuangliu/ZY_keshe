import json, os, re, collections
import numpy as np

base = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5"
d = json.load(open(os.path.join(base, "graph.json"), encoding="utf-8"))
comps = d["components"]
groups = json.load(open(r"D:\ProgramData\git_program\ZY_keshe\simulation\tree_groups.json", encoding="utf-8"))
grp = {}
for g, items in groups.items():
    for it in items:
        grp[it] = g

def frame(n):
    c = [c for c in comps if c["name"] == n][0]
    return np.array(c["world"]).reshape(4, 4)

anchor = "底盘1-1"
Wa = frame(anchor); Ra = Wa[:3, :3]; Ta = Wa[:3, 3]; Rai = Ra.T

from scipy.spatial.transform import Rotation
# Collect per-component meshes (visual + collision) from the static XML assets already exported.
# We'll instead emit a fresh MJCF: one body per component, each carrying its own mesh files,
# but the static XML already split each component into visual/collision STLs. Map mesh prefix.
xml_dir = r"D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5_mjcf\mjcf"
asset_dir = os.path.join(xml_dir, "assets")

# Parse existing static XML: mesh name -> file, and geom -> mesh + body name (which encodes component)
import xml.etree.ElementTree as ET
tree = ET.parse(os.path.join(xml_dir, "CheLiang_v5_static.xml"))
root = tree.getroot()
mesh_file = {}
for m in root.findall(".//asset/mesh"):
    mesh_file[m.get("name")] = m.get("file")

# component name -> list of (meshname, rgba, group)
body_meshes = collections.defaultdict(list)
for geom in root.findall(".//geom"):
    b = geom.get("name", "")
    # body name prefix before underscore visual/collision; body ancestry lost in static flat,
    # but mesh name prefix encodes the component link. Use mesh prefix instead.
    pass

# Build mesh prefix -> component by matching mesh_file stem prefix to link_name.
# link_name per component
link_of = {c["name"]: c.get("link_name") or c["name"] for c in comps}

def link_norm(s):
    return re.sub(r"[^a-z0-9]", "", s.lower())

# For each component, list exported STL whose stem prefix matches its normalized link.
mesh_files = sorted(os.listdir(asset_dir))
def comp_meshes(comp_name):
    ln = link_of[comp_name]
    key = re.sub(r"[^a-z0-9]", "", ln.lower())
    out = []
    for f in mesh_files:
        stem = f[:-4]
        norm = re.sub(r"[^a-z0-9]", "", stem.lower())
        # strip trailing numeric index
        stem_base = re.sub(r"_\d+$", "", stem)
        norm_base = re.sub(r"[^a-z0-9]", "", stem_base.lower())
        if norm_base == key:
            out.append(f)
    return out

for c in comps:
    n = c["name"]
    mf = comp_meshes(n)
    rel_t = Rai @ (frame(n)[:3, 3] - Ta)
    q = Rotation.from_matrix(Rai @ frame(n)[:3, :3]).as_quat()
    print(f"{grp.get(n,'?'):8s} {n} | rel={rel_t[0]:+.4f},{rel_t[1]:+.4f},{rel_t[2]:+.4f} | q={q[3]:.4f},{q[0]:.4f},{q[1]:.4f},{q[2]:.4f} | meshes={len(mf)}")
