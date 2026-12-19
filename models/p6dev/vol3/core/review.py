from optimize import *
import vtk
from vtk.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray,vtk_to_numpy
from PIL import Image,ImageDraw
code=(old.parent/'gallery.py').read_text()
exec(code[code.index('def color'):code.index('def load(')])
exec(code[code.index('def unit'):code.index('from sync')])
exec(code[code.index('def item'):code.index('def renderall')])
out=Image.new('RGB',(1440,1280),'#fff')
for j,k in enumerate(['trunk','rear_tray','left_yaw_roll','right_yaw_roll','left_roll_pitch','right_roll_pitch']):
 for i,v in enumerate([[.46,-1,.56],[-.46,1,-.46]]):
  if k.endswith('yaw_roll'):v=[1.7*x for x in v];v[0]=1 if i==0 else -1
  if k.endswith('roll_pitch'):v=[[1.45,-.25,.71],[-1.45,.25,-.41]][i]
  f=here/'data'/(k+str(i)+'.jpg')
  item(here/'cad'/(k+'.stl'),v,'#489887',f)
  out.paste(Image.open(f).resize((360,312)),(j%2*720+i*360,j//2*424))
  if i==0:ImageDraw.Draw(out).text((j%2*720+30,j//2*424+314),k,fill='#000')
out.save(here/'data/check.jpg',quality=92)
