# -*- coding: utf-8 -*-
import sys, os, numpy as np
SW_DIR=r'D:\program\solidworks\SOLIDWORKS'; sys.path.insert(0,SW_DIR)
import clr; clr.AddReference(os.path.join(SW_DIR,'SolidWorks.Interop.sldworks.dll'))
clr.AddReference(os.path.join(SW_DIR,'SolidWorks.Interop.swconst.dll'))
import SolidWorks.Interop.sldworks as sw

a=sw.SldWorks(); d=sw.IModelDoc2(a.ActiveDoc); asm=sw.IAssemblyDoc(d)
comps=list(asm.GetComponents(True))
for raw in comps:
    co=sw.IComponent2(raw)
    if '底盘1' not in co.Name2: continue
    mates=co.GetMates()
    for mraw in mates:
        mate=sw.IMate2(mraw)
        try:
            cnt=mate.GetMateEntityCount()
            et=mate.GetType()
            print('--- mate type', et, 'entities', cnt)
            for i in range(cnt):
                me=mate.MateEntity(i)
                ent=me.Reference
                etype=me.ReferenceType2
                try:
                    surf=ent.GetSurface()
                    print('   ent', etype, 'surface', surf)
                except Exception as e:
                    print('   ent', etype, 'name', getattr(ent,'Name',None))
        except Exception as e:
            print('mate err', e)
