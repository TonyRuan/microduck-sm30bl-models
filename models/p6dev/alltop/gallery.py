"""Orthographic views of actual meshes in CAD frame."""
import vtk,numpy as np,sys,json
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from vtk.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray,vtk_to_numpy
from xml.etree import ElementTree as ET
H=Path(__file__).resolve().parent;P=H
sys.path.insert(0,str(P/'P6G_Sim/P6/geom'))
from cadcheck import Guard
def color(s):return [int(s[i:i+2],16)/255 for i in (1,3,5)]
col={'head_L':'#e2e6dc','head_R':'#e2e6dc','body_L':'#d8e2d8','body_R':'#d8e2d8','lower_bill':'#f4a227','face':'#24555b'}
def load(root,stand=False):
 src=P/root/'P6/simulation/seat.xml'
 g=Guard(src)
 colors={q.get('name')[4:].replace('__','/'):np.fromstring(q.get('rgba'),sep=' ')[:3] for q in ET.parse(src).findall('.//geom[@class="art"]')}
 if stand:
  from scipy.spatial.transform import Rotation
  q=np.fromstring(ET.parse(src).find('.//key').get('qpos'),sep=' ');R,t=g.fk(q);rot=Rotation.from_quat(np.roll(q[3:7],-1)).as_matrix()
 shapes={}
 for name,node,v,f in g.raw:
  if stand:
   v=(v@R[0,node].T+t[0,node]-g.origin)@rot.T+q[:3]*1000.
   if name not in colors:colors[name]=[.44,.51,.52] if 'hardware'in name else [.18,.25,.25]
  if name not in colors:continue
  pd=vtk.vtkPolyData()
  pp=vtk.vtkPoints();pp.SetData(numpy_to_vtk(v.copy(),deep=True));pd.SetPoints(pp)
  cells=vtk.vtkCellArray();cells.SetData(3,numpy_to_vtkIdTypeArray(f.astype(np.int64).ravel(),deep=True));pd.SetPolys(cells)
  clean=vtk.vtkCleanPolyData();clean.SetInputData(pd)
  norms=vtk.vtkPolyDataNormals();norms.SetFeatureAngle(39);norms.SetInputConnection(clean.GetOutputPort());norms.SplittingOn();norms.ConsistencyOff()
  mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(norms.GetOutputPort())
  a=vtk.vtkActor();a.SetMapper(mapper)
  pr=a.GetProperty();pr.SetColor(*(color(col[name]) if name in col else colors[name]));pr.SetInterpolationToPhong();pr.SetAmbient(.26);pr.SetDiffuse(.79);pr.SetSpecular(.16);pr.SetSpecularPower(38)
  shapes[name]=(a,v)
 return shapes
def unit(v):return np.array(v)/np.linalg.norm(v)
def render(shapes,parts,view,size=(840,600),pad=.08,bg='#eef2ef',out=None):
 ren=vtk.vtkRenderer();ren.SetBackground(*color(bg));ren.SetUseSSAO(True);ren.SetSSAOBias(.33);ren.SetSSAORadius(8.0);ren.SetSSAOKernelSize(72);ren.SetSSAOBlur(True)
 win=vtk.vtkRenderWindow();win.SetOffScreenRendering(1);win.SetSize(*size);win.SetMultiSamples(0);win.AddRenderer(ren)
 vertices=[]
 for key,(a,v) in shapes.items():
  if parts and key not in parts:continue
  ren.AddActor(a);vertices.append(v)
 z=unit(view);x=unit(np.cross([0,0,1],z));y=np.cross(z,x);M=np.stack((x,y,z)).T
 w=np.vstack(vertices)@M;ctr=(.5*(w.min(0)+w.max(0)))@M.T;scale=max(np.ptp(w[:,0])*size[1]/size[0],np.ptp(w[:,1]))*(1+pad)/2
 cam=ren.GetActiveCamera();cam.SetFocalPoint(*ctr);cam.SetPosition(*(ctr+z*900));cam.SetViewUp(*y);cam.ParallelProjectionOn();cam.SetParallelScale(scale);ren.ResetCameraClippingRange()
 for u,power in [([-.65,.92,1],.95),([.85,.1,.4],.39),([.4,.82,-.65],.6),([-.4,-.6,.6],.16)]:
  light=vtk.vtkLight();light.SetPosition(*(ctr+unit(M@u)*1000));light.SetFocalPoint(*ctr);light.SetIntensity(power);ren.AddLight(light)
 win.Render();grab=vtk.vtkWindowToImageFilter();grab.SetInput(win);grab.ReadFrontBufferOff();grab.Update()
 im=Image.fromarray(vtk_to_numpy(grab.GetOutput().GetPointData().GetScalars()).reshape(size[1],size[0],3)[::-1].copy())
 win.Finalize()
 if out:im.save(out)
 return im
from sync import D,R,A,sha,read
import trimesh as tm
out=D/'gallery';out.mkdir(exist_ok=True)
def item(f,view,color1,outfile):
 m=tm.load(f,process=False)
 pd=vtk.vtkPolyData();points=vtk.vtkPoints();points.SetData(numpy_to_vtk(m.vertices.copy(),deep=True));pd.SetPoints(points)
 cells=vtk.vtkCellArray();cells.SetData(3,numpy_to_vtkIdTypeArray(m.faces.astype(np.int64).ravel(),deep=True));pd.SetPolys(cells)
 clean=vtk.vtkCleanPolyData();clean.SetInputData(pd)
 norm=vtk.vtkPolyDataNormals();norm.SetFeatureAngle(44);norm.SetInputConnection(clean.GetOutputPort());norm.SplittingOn();norm.ConsistencyOff()
 mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(norm.GetOutputPort());a=vtk.vtkActor();a.SetMapper(mapper)
 pr=a.GetProperty();pr.SetColor(*color(color1));pr.SetInterpolationToPhong();pr.SetAmbient(.25);pr.SetDiffuse(.79);pr.SetSpecular(.11);pr.SetSpecularPower(30)
 im=render({'part':(a,m.vertices)},None,view,size=(940,700),pad=.16,bg='#edf2ef')
 im.save(outfile,quality=94,subsampling=0)
def renderall():
 dirs=['joint','core','leg','neck']
 todo=[(g,f) for g in dirs for f in sorted((D/g/'print').glob('*.stl'))]
 todo.extend([('shell',f)for f in (D.parent/'topo/strong/P6F_Skins/print').glob('*.stl')])
 for g,f in todo:
  k=f.stem
  if len(sys.argv)>1 and k not in sys.argv[1:]:continue
  old=(A if g!='shell'else D.parent/'P6B_FDM')/'print'/f.name
  for n,p in enumerate([old,f]):
   view=dict(F01_fixed_saddle=[1,-.49,.61],F02_moving_fork=[.58,-.53,1],F03_drive_cheek=[.16,-.35,1.25],rear_tray=[.45,-.48,1.],head_carrier=[.5,-.75,1.],trunk=[.28,-.57,1],left_roll_pitch=[1.2,-.6,.8],right_roll_pitch=[1.2,-.6,.8],head_R=[-.65,-.87,.98],head_L=[.65,-.87,.98]).get(k,[.3,-.52,1.1])
   img=out/(k+str(n)+'.jpg');log=img.with_suffix('.txt')
   sig=sha(p)+str(view)
   if not log.exists()or log.read_text()!=sig:
    item(p,view,'#b4c2c7' if n==0 else '#55b4a7',img);log.write_text(sig)
  print(k,flush=True)
if __name__=='__main__':renderall()
