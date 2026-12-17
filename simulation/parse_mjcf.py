# -*- coding: utf-8 -*-
import os, re
HERE=os.path.dirname(os.path.abspath(__file__))
xmlp=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_fix.xml')
src=open(xmlp,encoding='utf-8').read()
# 列出所有 body 及其关节
bodies=re.findall(r'<body name="([^"]+)"[^>]*>(.*?)</body>', src, re.S)
print("body 数", len(bodies))
for name,body in bodies:
    j=re.search(r'<joint name="([^"]+)" type="([^"]+)"', body)
    if j:
        print(f"  {name[:30]:<30} joint={j.group(1)[:34]} type={j.group(2)}")
