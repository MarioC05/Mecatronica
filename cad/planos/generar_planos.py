"""Genera FCStd TechDraw y laminas SVG/PDF desde el catalogo de fuentes.
Ejecutar con el Python de FreeCAD (FreeCAD, Part, TechDraw y PySide6).
No modifica los documentos fuente. Los STL se conservan como referencia de revision.
"""
from pathlib import Path
import json, math, html, csv, sys, os, time, subprocess
import FreeCAD as App
import Part, TechDraw
from PySide6 import QtCore, QtGui, QtSvg, QtWidgets

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[2]
CATALOG = json.loads((BASE/'catalogo_fuentes.json').read_text())
for folder in ['freecad','svg','pdf','plantillas']:
 (BASE/folder).mkdir(exist_ok=True)
app = None
App.ParamGet('User parameter:BaseApp/Preferences/Document').SetInt('CountBackupFiles', 0)
cache={}

def esc(s): return html.escape(str(s))
def text(x,y,s,size=2.6,anchor='start',weight='normal'):
 return f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}" fill="#182a36" stroke="none">{esc(s)}</text>'
def line(x1,y1,x2,y2,stroke='#263b48',width=.18):
 return f'<path d="M{x1},{y1} L{x2},{y2}" fill="none" stroke="{stroke}" stroke-width="{width}"/>'
def fmt(v):return f'{v:.2f}'.rstrip('0').rstrip('.')
def source_shape(spec):
 f=spec['source']
 if f not in cache:cache[f]=App.openDocument(str(ROOT/f))
 doc=cache[f]
 shapes=[doc.getObject(n).Shape.copy() for n in spec.get('objects',[spec['obj']])]
 return shapes[0] if len(shapes)==1 else Part.makeCompound(shapes)

def orient(s):
 b=s.BoundBox
 axes=[App.Vector(1,0,0),App.Vector(0,1,0),App.Vector(0,0,1)]
 order=sorted(range(3),key=lambda i:[b.XLength,b.YLength,b.ZLength][i],reverse=True)
 x,y=[axes[i] for i in order[:2]]; z=x.cross(y)
 rot=App.Rotation(x,y,z,'ZXY').inverted()
 s.transformShape(rot.toMatrix())
 s.translate(-s.BoundBox.Center)
 return s,rot

def box_edges(v):
 es=v.getVisibleEdges()
 if not es:raise RuntimeError('Vista sin aristas: '+v.Name)
 return Part.makeCompound(es).BoundBox

def add_dim(doc,page,view,typ,refs,x,y,name):
 dim=doc.addObject('TechDraw::DrawViewDimension',name)
 page.addView(dim);dim.Type=typ;dim.References2D=[(view,refs)]
 dim.X=x;dim.Y=y;dim.FormatSpec='%.2w';dim.ShowUnits=False
 return dim

def cosmetic_dimension(doc,page,view,typ,a,b,x,y,name):
 n=len(view.getVisibleVertexes())
 view.makeCosmeticVertex(App.Vector(a[0],-a[1],0))
 view.makeCosmeticVertex(App.Vector(b[0],-b[1],0))
 return add_dim(doc,page,view,typ,(f'Vertex{n}',f'Vertex{n+1}'),x,y,name)

def dims_svg_horizontal(x0,x1,y0,y1,y,value):
 c=(x0+x1)/2
 s=line(x0,y0,x0,y+1.5)+line(x1,y1,x1,y+1.5)+line(x0,y,x1,y)
 for x,sign in [(x0,1),(x1,-1)]:
  s+=f'<path d="M{x},{y} l{sign*2},-0.65 l0,1.3 Z" fill="#263b48"/>'
 s+=f'<rect x="{c-7}" y="{y-3.5}" width="14" height="3.6" fill="white"/>'
 return s+text(c,y-.7,value,2.7,'middle')
def dims_svg_vertical(x0,x1,y0,y1,x,value):
 c=(y0+y1)/2
 s=line(x0,y0,x-1.5,y0)+line(x1,y1,x-1.5,y1)+line(x,y0,x,y1)
 for y,sign in [(y0,1),(y1,-1)]:
  s+=f'<path d="M{x},{y} l-0.65,{sign*2} l1.3,0 Z" fill="#263b48"/>'
 s+=f'<g transform="translate({x-1},{c}) rotate(-90)"><rect x="-7" y="-3" width="14" height="4" fill="white"/>'+text(0,0,value,2.7,'middle')+'</g>'
 return s

def cylinders(shape):
 rows=[]; seen=set()
 for f in shape.Faces:
  sf=f.Surface
  if not isinstance(sf,Part.Cylinder):continue
  ax=sf.Axis;center=sf.Center;uv=f.ParameterRange
  # V representa la coordenada axial en una superficie cilindrica.
  a=center+ax*uv[2];b=center+ax*uv[3]
  if tuple(ax)<tuple(-ax):ax=-ax
  bb=shape.BoundBox
  c=(a+b)*.5-App.Vector(bb.XMin,bb.YMin,bb.ZMin)
  row=[round(2*sf.Radius,4),*[round(v,4) for v in (c.x,c.y,c.z)],*[round(v,4) for v in (ax.x,ax.y,ax.z)],round((b-a).Length,4)]
  key=tuple(row)
  if key not in seen:seen.add(key);rows.append(row)
 return rows

def generate(spec):
 raw=source_shape(spec)
 projection=raw.copy()
 if spec.get('projection')=='pcb':
  projection=max(raw.Solids,key=lambda s:s.Volume).copy()
 shape,rot=orient(projection)
 doc=App.newDocument(spec['id'].replace('-','_'))
 doc.Label=spec['id']+' - '+spec['name']
 o=doc.addObject('Part::Feature','Pieza');o.Label=spec['name'];o.Shape=shape
 for k,val in [('Fuente',spec['source']),('ObjetoFuente',','.join(spec.get('objects',[spec['obj']]))),('STL',spec['stl']),('Estado',spec['status']),('Material',spec['material'])]:
  o.addProperty('App::PropertyString',k,'Trazabilidad');setattr(o,k,val)
 if spec.get('projection')=='pcb':
  full=doc.addObject('Part::Feature','ModeloCompleto')
  full.Label='PCA9685 completo: mostrar para ver conectores y pines'
  fullshape=raw.copy();fullshape.transformShape(rot.toMatrix());fullshape.translate(-fullshape.BoundBox.Center)
  full.Shape=fullshape;full.Visibility=False
  o.Label='Placa PCB (representacion de la lamina)'
 page=doc.addObject('TechDraw::DrawPage','Plano');page.Label=spec['id']
 template=doc.addObject('TechDraw::DrawSVGTemplate','Plantilla')
 # A4 apaisado; vistas alineadas por filas/columnas, con espacio para acotacion.
 views=[]
 layout=[('Planta',(0,0,1),(1,0,0),86,64),('Alzado',(0,-1,0),(1,0,0),86,133),('Perfil',(1,0,0),(0,1,0),225,64),('Isometrica',(1,-1,1),(1,1,0),225,133)]
 # Primera plantilla establece el tamano de pagina antes de calcular vistas.
 placeholder=BASE/'plantillas'/(spec['filename']+'.svg')
 placeholder.write_text('<svg xmlns="http://www.w3.org/2000/svg" width="297mm" height="210mm" viewBox="0 0 297 210"></svg>')
 template.Template=str(placeholder);page.Template=template
 for name,direction,xd,x,y in layout:
  v=doc.addObject('TechDraw::DrawViewPart',name);v.Source=[o];v.Direction=direction;v.XDirection=xd;v.ScaleType='Custom';v.Scale=1
  v.HardHidden=False;v.SmoothVisible=False;v.SeamVisible=False
  page.addView(v);v.X=x;v.Y=210-y
  views.append(v)
 doc.recompute()
 deadline=time.monotonic()+120
 while any(not v.getVisibleEdges() for v in views):
  time.sleep(.02)
  if time.monotonic()>deadline:raise RuntimeError('Tiempo de proyeccion agotado')
 bounds=[box_edges(v) for v in views]
 capacity=[(128,42),(128,34),(78,42),(78,42)]
 fit=min(min(w/max(b.XLength,.001),h/max(b.YLength,.001)) for b,(w,h) in zip(bounds,capacity))
 preferred=[.1,.125,.2,.25,.5,1,2,2.5,4,5,10]
 scale=max((s for s in preferred if s<=fit),default=fit*.95)
 for v in views:v.Scale=scale
 page.Scale=scale
 doc.recompute()
 b=bounds[0];v=views[0];x,y=layout[0][3:]
 dimensions=[]
 dimensions.append(cosmetic_dimension(doc,page,v,'DistanceX',(b.XMin,b.YMin),(b.XMax,b.YMin),x,210-(y-b.YMin*scale+8),'Largo'))
 dimensions.append(cosmetic_dimension(doc,page,v,'DistanceY',(b.XMin,b.YMin),(b.XMin,b.YMax),x+b.XMin*scale-8,210-y,'Ancho'))
 b1=bounds[1];v1=views[1];x1,y1=layout[1][3:]
 dimensions.append(cosmetic_dimension(doc,page,v1,'DistanceY',(b1.XMin,b1.YMin),(b1.XMin,b1.YMax),x1+b1.XMin*scale-8,210-y1,'Alto'))
 # Cotas de diametro ligadas a aristas circulares visibles, sin inferir roscas.
 circles=[];seen=set()
 for vi in [0,1,2]:
  for ei,e in enumerate(views[vi].getVisibleEdges()):
   c=e.Curve
   if isinstance(c,Part.Circle) and e.isClosed() and c.Radius/scale>.5:
    key=round(c.Radius/scale,3)
    if key not in seen:circles.append((c.Radius/scale,vi,ei,c.Center/scale));seen.add(key)
 circles.sort(key=lambda c:c[0]);circles=circles[:3]
 for n,(radius,vi,ei,center) in enumerate(circles):
  vx,vy=layout[vi][3:]
  dimensions.append(add_dim(doc,page,views[vi],'Diameter',(f'Edge{ei}',),vx+25,210-(vy-16+n*7),f'Diametro{n+1}'))
 doc.recompute()
 for dim in dimensions:
  if not dim.isValid() or 'Invalid' in dim.State:raise RuntimeError(dim.Name+' '+dim.getStatusString())
 measured=[float(d.getRawValue()) for d in dimensions[:3]]
 expected=[b.XLength,b.YLength,b1.YLength]
 if max(abs(x-y) for x,y in zip(measured,expected))>1e-4:raise RuntimeError('Cotas incoherentes '+repr(measured)+repr(expected))
 common='<g font-family="DejaVu Sans, sans-serif">'
 common+='<rect x="7" y="7" width="283" height="196" fill="none" stroke="#263b48" stroke-width="0.35"/>'
 common+=text(12,15,'ELTRONICO / DESPIECE Y REPUESTOS',3.3,weight='bold')+text(285,15,spec['id'],3.8,'end','bold')
 title=spec['name'].replace('_',' ')
 common+=text(12,22,title,3.7 if len(title)<56 else 2.8,weight='bold')
 common+=line(7,26,290,26)+text(12,31,spec['status'],2.5)
 for n,di,xd,x,y in layout:common+=text(x,y-27,n.upper(),2.5,'middle')
 common+=line(7,164,290,164)
 common+=text(12,170,'Unidades: mm  |  Cotas nominales del CAD, sin tolerancias asignadas  |  Proyeccion: tercer diedro',2.3)
 common+=text(12,175,'Envolvente local: '+ ' x '.join(fmt(v) for v in expected)+' mm. Los diametros marcados corresponden a aristas visibles.',2.3)
 common+=text(12,180,'Material: '+spec['material']+'  |  Escala: '+(f'{fmt(scale)}:1' if scale>=1 else f'1:{fmt(1/scale)}')+'  |  A4 horizontal  |  19/12/2026',2.4)
 # Rutas largas divididas sin perder el origen completo (tambien en el catalogo).
 ref='Fuente: '+spec['source']+' :: '+','.join(spec.get('objects',[spec['obj']]))
 import textwrap
 for i,row in enumerate(textwrap.wrap(ref,width=139,break_long_words=True,break_on_hyphens=False)[:2]):common+=text(12,185+4*i,row,2.0)
 common+=text(12,195,'STL: '+(spec['stl'].replace('cad/stl/','') if spec['stl'] else 'sin STL individual en entrega; referencia del ensamble'),1.85)
 common+=text(12,200,'Geometria y acotacion editables en FreeCAD / TechDraw. No deducir roscas ni ajustes de los modelos comerciales.',2.1)
 common+='</g>'
 root='<svg xmlns="http://www.w3.org/2000/svg" width="297mm" height="210mm" viewBox="0 0 297 210">'
 placeholder.write_text(root+common+'</svg>')
 # Forzar recarga de la plantilla y guardarla incorporada al archivo FCStd.
 template.Template='';template.Template=str(placeholder);doc.recompute()
 sheet=root+'<rect width="297" height="210" fill="white"/>'+common
 for v,(name,direction,xd,x,y) in zip(views,layout):
  svg=TechDraw.projectToSVG(Part.makeCompound(v.getVisibleEdges()),App.Vector(0,0,1))
  svg=svg.replace('stroke-width="1.0"','stroke-width="0.22"')
  sheet+=f'<g transform="translate({x},{y})">'+svg+'</g>'
 sheet+=dims_svg_horizontal(layout[0][3]+b.XMin*scale,layout[0][3]+b.XMax*scale,layout[0][4]-b.YMin*scale,layout[0][4]-b.YMin*scale,layout[0][4]-b.YMin*scale+8,fmt(expected[0]))
 sheet+=dims_svg_vertical(layout[0][3]+b.XMin*scale,layout[0][3]+b.XMin*scale,layout[0][4]-b.YMax*scale,layout[0][4]-b.YMin*scale,layout[0][3]+b.XMin*scale-8,fmt(expected[1]))
 sheet+=dims_svg_vertical(x1+b1.XMin*scale,x1+b1.XMin*scale,y1-b1.YMax*scale,y1-b1.YMin*scale,x1+b1.XMin*scale-8,fmt(expected[2]))
 for n,(radius,vi,ei,center) in enumerate(circles):
  vx,vy=layout[vi][3:];cx=vx+center.x*scale;cy=vy-center.y*scale
  tx=vx+25;ty=vy-16+n*7
  sheet+=line(cx,cy,tx-2,ty-.8)+f'<circle cx="{cx}" cy="{cy}" r=".55" fill="#263b48"/>'
  sheet+='<rect x="'+str(tx-1)+'" y="'+str(ty-3)+'" width="21" height="4" fill="white"/>'+text(tx,ty,'Ø'+fmt(radius*2),2.6)
 sheet+='</svg>'
 svgfile=BASE/'svg'/(spec['filename']+'.svg');svgfile.write_text(sheet)
 doc.recompute();doc.saveAs(str(BASE/'freecad'/(spec['filename']+'.FCStd')))
 result={**spec,'scale':scale,'envelope_mm':expected,'native_dimensions':[float(d.getRawValue()) for d in dimensions], 'solid_count':len(shape.Solids),'shape_valid':shape.isValid(),'rotation_quaternion':list(rot.Q),'cylinders':cylinders(shape)}
 App.closeDocument(doc.Name)
 return result


def export_pdfs(results):
 app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
 for spec in results:
  svgfile=BASE/'svg'/(spec['filename']+'.svg')
  renderer=QtSvg.QSvgRenderer(str(svgfile))
  if not renderer.isValid():raise RuntimeError('SVG no valido')
  writer=QtGui.QPdfWriter(str(BASE/'pdf'/(spec['filename']+'.pdf')))
  writer.setPageSize(QtGui.QPageSize(QtGui.QPageSize.A4));writer.setPageOrientation(QtGui.QPageLayout.Landscape);writer.setPageMargins(QtCore.QMarginsF(0,0,0,0));writer.setResolution(300)
  writer.setTitle(spec['id']+' '+spec['name']);writer.setCreator('FreeCAD 1.1.4 / TechDraw')
  painter=QtGui.QPainter(writer);renderer.render(painter,QtCore.QRectF(0,0,writer.width(),writer.height()));painter.end()

if __name__=='__main__':
 results=[]
 selected=sys.argv[1:] if len(sys.argv)>1 else []
 try:
  for spec in CATALOG:
   if selected and spec['id'] not in selected:continue
   print('GENERANDO',spec['id'],spec['name'],flush=True)
   results.append(generate(spec))
  export_pdfs(results)
  path=BASE/('verificacion.json' if not selected else 'verificacion_muestra.json')
  path.write_text(json.dumps(results,indent=2,ensure_ascii=False)+'\n')
  if not selected:
   with (BASE/'superficies_cilindricas.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['id','pieza','superficie','diametro_mm','centro_x_mm','centro_y_mm','centro_z_mm','eje_x','eje_y','eje_z','extension_axial_mm'])
    for r in results:
     for i,row in enumerate(r['cylinders'],1):w.writerow([r['id'],r['name'],i,*row])
   subprocess.run(['pdfunite',*[str(BASE/'pdf'/(r['filename']+'.pdf')) for r in results],str(BASE.parents[1]/'docs/planos_piezas.pdf')],check=True)
 finally:
  for doc in list(cache.values()):App.closeDocument(doc.Name)
