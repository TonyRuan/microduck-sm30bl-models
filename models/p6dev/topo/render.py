"""Orthographic views of actual meshes in CAD frame."""
import vtk,numpy as np,sys,json
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from vtk.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray,vtk_to_numpy
from xml.etree import ElementTree as ET
H=Path(__file__).resolve().parent;P=H.parent
sys.path.insert(0,str(P/'P6E_Sim/P6/geom'))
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
if __name__=='__main__':
 root=sys.argv[1];k=load(root)
 key='D' if root=='P6E_Sim' else 'B'
 for i,(s,view,dim) in enumerate([(None,[.86,-1,.49],(1040,1430)),(['head_L','head_R','face','lower_bill'],[.87,-1,.56],(1200,810)),(['body_L','body_R'],[.62,1,.58],(840,580)),(['lower_bill'],[-.45,-.43,1],(760,595)),(['face'],[1,.05,.06],(800,440)),(['head_L'],[-.4,1,.64],(1020,620)),(['head_R'],[.4,-1,.64],(1020,620))]):
  render(k,s,view,dim,out=H/f'{key}{i}.png')
  print(i,flush=True)
