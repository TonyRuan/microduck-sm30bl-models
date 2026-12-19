from pathlib import Path
import sys
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D.parent/'alltop'))
from gallery import *
from place import original
def actor(m,c):
 pd=vtk.vtkPolyData();points=vtk.vtkPoints();points.SetData(numpy_to_vtk(m.vertices.copy(),deep=True));pd.SetPoints(points)
 cells=vtk.vtkCellArray();cells.SetData(3,numpy_to_vtkIdTypeArray(m.faces.astype(np.int64).ravel(),deep=True));pd.SetPolys(cells)
 norm=vtk.vtkPolyDataNormals();norm.SetFeatureAngle(47);norm.SetInputData(pd);norm.SplittingOn();norm.ConsistencyOff()
 mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(norm.GetOutputPort());a=vtk.vtkActor();a.SetMapper(mapper)
 pr=a.GetProperty();pr.SetColor(*color(c));pr.SetInterpolationToPhong();pr.SetAmbient(.29);pr.SetDiffuse(.76);pr.SetSpecular(.11);pr.SetSpecularPower(30)
 return a,m.vertices
def draw(m,angle,color0='#58b6a4',size=(790,530)):
 return render({0:actor(m,color0)},{0},angle,size=size,pad=.14,bg='#eef4f2')
if __name__=='__main__':
 root=Path(__file__).resolve().parent
 for tag in sys.argv[1:]:
  for s in 'LR':
   f=root/f'upper/t{tag}/cad/head_{s}.stl'
   if not f.exists():continue
   m=tm.load(f);print(f.name,len(m.faces),flush=True)
   for n,a in enumerate([[.3,.9,.6],[-.45,-.87,.5],[.38,.22,-1]]):draw(m,a,size=(570,350)).save(root/f'upper/t{tag}/{s}{n}.jpg')
