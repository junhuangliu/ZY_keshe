# -*- coding: utf-8 -*-
import json, os
new=json.load(open(r'D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang\CheLiang\graph.json',encoding='utf-8'))
for c in new['components']:
    print(c['name'][:30], '|', os.path.basename(c['part_path'])[:40], '|', c['mesh_file'])
