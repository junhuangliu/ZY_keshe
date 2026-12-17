# -*- coding: utf-8 -*-
import json, os
p = r'D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang_v5\CheLiang_v5\graph.json'
d = json.load(open(p, encoding='utf-8'))
comps = d['components']; edges = d['edges']
print('comps', len(comps), 'edges', len(edges))
print('comp keys:', list(comps[0].keys()))
parent = {}
for e in edges:
    parent[e['b']] = e['a']
for c in comps:
    cid = c.get('id') or c.get('name')
    par = parent.get(cid)
    print(f"{c.get('name'):42s} parent={par} fixed={c.get('fixed')}")
