# -*- coding: utf-8 -*-
import json, numpy as np
new=json.load(open(r'D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v2\CheLiang\graph.json',encoding='utf-8'))
for c in new['components']:
    if 'X35' in c['name']:
        M=np.array(c['world']).reshape(4,4)
        print(c['name'].ljust(28), 't=', np.round(M[:3,3],4).tolist(), 'fixed=', c['fixed'], 'dof=', c['dof'])
