"""Vistas isometricas de los solidos FreeCAD para las hojas de piezas del manual.
Requiere Python de FreeCAD, NumPy y Matplotlib. No modifica los modelos.
"""
from pathlib import Path
import json,zipfile,xml.etree.ElementTree as ET
import FreeCAD,Part,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
ROOT=Path(__file__).resolve().parents[1]
PLANOS=ROOT.parent/'cad/planos'
cat=json.loads((PLANOS/'catalogo_fuentes.json').read_text())
right=np.array([1.,1.,0.])/np.sqrt(2)
up=np.array([-1.,1.,2.])/np.sqrt(6)
view=np.array([1.,-1.,1.])/np.sqrt(3)
light=np.array([.3,-.4,1.]);light/=np.linalg.norm(light)
results=[]
for row in cat:
 f=PLANOS/'freecad'/(row['filename']+'.FCStd')
 with zipfile.ZipFile(f) as z:
  root=ET.fromstring(z.read('Document.xml'))
  objname='ModeloCompleto' if row['id']=='ELT-100' else 'Pieza'
  obj=next(o for o in root.find('ObjectData') if o.get('name')==objname)
  pp=next(p for p in obj.find('Properties') if p.get('name')=='Shape')
  s=Part.Shape();s.importBrepFromString(z.read(pp.find('Part').get('file')).decode())
 verts,faces=s.tessellate(.22)
 v=np.array([[p.x,p.y,p.z] for p in verts]);t=v[np.asarray(faces)]
 normals=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]);lens=np.linalg.norm(normals,axis=1);keep=lens>1e-10
 t=t[keep];normals=normals[keep]/lens[keep,None]
 front=normals@view>-.001;t=t[front];normals=normals[front]
 order=np.argsort(np.mean(t@view,axis=1));t=t[order];normals=normals[order]
 proj=np.stack((t@right,t@up),axis=-1)
 shade=.50+.50*np.clip(normals@light,0,1)
 colors=np.array([.25,.60,.68])[None,:]*shade[:,None]
 fig,ax=plt.subplots(figsize=(4.8,3.3),dpi=210)
 ax.add_collection(PolyCollection(proj,facecolors=colors,edgecolors=colors,linewidths=.12,antialiaseds=False))
 lo=proj.min(axis=(0,1));hi=proj.max(axis=(0,1));mid=(hi+lo)/2;span=max(hi[0]-lo[0],(hi[1]-lo[1])*4.8/3.3)*1.12
 ax.set_xlim(mid[0]-span/2,mid[0]+span/2);height=span*3.3/4.8;ax.set_ylim(mid[1]-height/2,mid[1]+height/2)
 ax.set_aspect('equal');ax.axis('off');fig.subplots_adjust(0,0,1,1)
 name='cad_'+row['id'][4:]+'.png';fig.savefig(ROOT/'figuras'/name,facecolor='white');plt.close(fig)
 results.append(dict(id=row['id'],imagen='figuras/'+name,fuente=str(f.relative_to(ROOT.parent)),objeto=objname))
 print(row['id'],len(faces),flush=True)
(ROOT/'figuras/catalogo_cad_fuentes.json').write_text(json.dumps(results,indent=2)+'\n')
