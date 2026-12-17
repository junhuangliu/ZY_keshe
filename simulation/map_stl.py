# -*- coding: utf-8 -*-
import json, os, re
base=r'D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang'
mj=os.path.join(r'D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_mjcf\mjcf','assets')
g=json.load(open(os.path.join(base,'graph.json'),encoding='utf-8'))
pref={}
for f in os.listdir(mj):
    m=re.match(r'(.+?)_\d+\.stl$',f)
    pref.setdefault(m.group(1) if m else f[:-4],[]).append(f)
def stem(s): return re.sub(r'_2$','',s)
for c in g['components']:
    ln=c['link_name']
    stl=pref.get(ln) or pref.get(stem(ln)) or []
    print(f"{c['name'][:24]:<24} {ln:<42} nstl={len(stl)}")
