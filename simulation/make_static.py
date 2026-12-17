# -*- coding: utf-8 -*-
# 临时把所有 hinge 关节改为固定（移除 <joint> 标签），生成纯静态不抽搐模型。
# 静态预览用；后续按装配树重排后再恢复 5 个主动关节。
import os, re
HERE=os.path.dirname(os.path.abspath(__file__))
srcp=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_fix.xml')
src=open(srcp,encoding='utf-8').read()

# 1) 去掉所有 <joint .../> 自闭合标签
n_joint=len(re.findall(r'<joint\b[^>]*/>', src))
src2=re.sub(r'<joint\b[^>]*/>', '', src)

# 2) 去掉 actuator 段（防止对已固定关节发指令）
src2=re.sub(r'<actuator>.*?</actuator>', '', src2, flags=re.S)

# 3) 去掉 keyframe（关节数已变，旧 qpos 长度不匹配）
src2=re.sub(r'<keyframe>.*?</keyframe>', '', src2, flags=re.S)

out=os.path.join(HERE,'sw_graph','CheLiang_mjcf','mjcf','CheLiang_static.xml')
open(out,'w',encoding='utf-8').write(src2)
print("移除关节数:", n_joint, "->", out)
