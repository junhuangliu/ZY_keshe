# -*- coding: utf-8 -*-
import os, sys, json, numpy as np, win32com.client, pythoncom
SWDIR=r'D:\program\solidworks\SOLIDWORKS'
import clr
clr.AddReference(os.path.join(SWDIR,'SolidWorks.Interop.sldworks.dll'))
clr.AddReference(os.path.join(SWDIR,'SolidWorks.Interop.swconst.dll'))
import SolidWorks.Interop.sldworks as Sld

pythoncom.CoInitialize()
sw=win32com.client.Dispatch('SldWorks.Application')
sw.Visible=True
print('sw visible', sw.Visible, 'docCount', sw.GetOpenDocumentCount())
doc=sw.ActiveDoc
print('doc', doc.GetTitle() if doc else None)
# list open docs
openDocs=sw.GetOpenDocuments()
print('open', openDocs)
asm=sw.ISldWorks(doc) if hasattr(sw,'ISldWorks') else doc
# get assembly doc
import SolidWorks.Interop.swconst as swc
swApp=sw
model=swApp.ActiveDoc
asmDoc=model.IAssemblyDoc
comps=asmDoc.GetComponents(False)
print('n comps', len(comps))
g=json.load(open(r'D:\ProgramData\git_program\ZY_keshe\simulation\sw_graph\CheLiang\graph.json',encoding='utf-8'))
by={c['name']:c for c in g['components']}
rows=[]
for raw in comps:
    c=raw
    try:
        nm=c.Name2
    except Exception:
        nm=c.Name
    # transform: Component2.Transform2 -> MathTransform
    try:
        xf=c.Transform2
        mat=xf.ArrayData  # 16 elements? MathTransform matrix
        arr=np.array(mat)
        # SW math transform: 12 + 4? ArrayData returns 4x4 row-major
        M=arr.reshape(4,4)
    except Exception as e:
        M=None
    rows.append((nm,c,M))
for nm,c,M in rows[:8]:
    print(nm, 'M=', np.round(M[:3,3],3).tolist() if M is not None else None)
# save
import pickle
pickle.dump([(nm, M.tolist() if M is not None else None) for nm,c,M in rows],
            open(r'D:\ProgramData\git_program\ZY_keshe\simulation\_sw_transforms.pkl','wb'))
