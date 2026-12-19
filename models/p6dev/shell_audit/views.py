from inspectmesh import *
import io
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
sys.path.insert(0,str(P/'alltop'))
from gallery import vtk,render,numpy_to_vtk,numpy_to_vtkIdTypeArray,color
@lru_cache(None)
def font(n):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',n)
def item(m,c):
 pd=vtk.vtkPolyData();points=vtk.vtkPoints();points.SetData(numpy_to_vtk(m.vertices.copy(),deep=True));pd.SetPoints(points)
 cells=vtk.vtkCellArray();cells.SetData(3,numpy_to_vtkIdTypeArray(m.faces.astype(np.int64).ravel(),deep=True));pd.SetPolys(cells)
 norm=vtk.vtkPolyDataNormals();norm.SetFeatureAngle(44);norm.SetInputData(pd);norm.SplittingOn();norm.ConsistencyOff()
 mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(norm.GetOutputPort());a=vtk.vtkActor();a.SetMapper(mapper)
 pr=a.GetProperty();pr.SetColor(*color(c));pr.SetInterpolationToPhong();pr.SetAmbient(.29);pr.SetDiffuse(.76);pr.SetSpecular(.11);pr.SetSpecularPower(30)
 return a,m.vertices
def images(tag):
 imgs=D/'images';imgs.mkdir(exist_ok=True)
 for label,c in [('old','#b5c6cd'),('blank','#f4c077'),('test','#52b9a9')]:
  pieces={}
  for s in 'LR':
   f={'old':P/f'alltop/P6G_Sim/P6/simulation/assets/head_{s}.stl','blank':D/('fixed_L.stl' if s=='L' else 'stock_R.stl'),'test':D/tag/f'cad/head_{s}.stl'}[label]
   pieces[s]=item(tr.load(f),c)
  for i,d in enumerate([(.25,-.78,1.),(0,-.01,1.),(.25,-.1,-1),(.2,1,.54),(-.24,-1,.22)]):
   pic=render(pieces,None,d,size=(1152,840),pad=.14,bg='#eff4f1')
   pic.save(imgs/f'{label}{i}.jpg',quality=94,subsampling=0)
def poster(tag):
 out=Image.new('RGB',(1920,1090),'#fafbf8');draw=ImageDraw.Draw(out)
 def t(x,y,z,n,c='#153d43'):draw.text((x,y),z,font=font(n),fill=c,anchor='lt')
 t(44,36,'头壳复核   /   让材料重新穿过旧窗口',52)
 t(44,116,'同一安装坐标下的两半壳体，分别从右上方和左侧观察。安装孔、前面板接口和关节让位保留。',29,'#426368')
 for i,(key,title) in enumerate([('old','01   P6G   ·   原版'),('blank','02   修复并回填后的求解底模'),('test','03   重新求解的试算件')]):
  x=44+i*620
  t(x,185,title,32)
  for j,n in enumerate([0,3]):
   a=Image.open(D/f'images/{key}{n}.jpg')
   a=a.crop((0,38,1152,802)).resize((590,391),Image.Resampling.LANCZOS)
   out.paste(a,(x,240+j*403))
 t(44,1046,'局部几何与静力对照  /  未替换 P6G 整机打印包  /  未验证散热、实物强度与整机跌落',24,'#566e72')
 out.save(D/'compare.png')
 out.resize((960,545),Image.Resampling.LANCZOS).save(D/'small.png')
if __name__=='__main__':images(sys.argv[1]);poster(sys.argv[1])
